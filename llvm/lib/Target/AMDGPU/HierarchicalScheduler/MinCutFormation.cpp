//===- MinCutFormation.cpp - dagP min-cut subgraph formation -------------===//
//
// Group a region's instructions by acyclic min-cut of the data-dependency
// DAG, computed in-process by the linked dagP partitioner. The region is
// serialized to a temp .dot, read back with dagP_read_graph, and partitioned
// with dagP_partition_from_dgraph — all in this process (no child process).
// Building dagP's in-memory graph directly (skipping the temp file) is a
// possible later optimization; for now we reuse dagP's own .dot reader.
//
// Map-back is fact-based (read from dagP's own output, not guessed):
//   * .dot node names are graph_local_ids.
//   * dagP renumbers names to internal ids and records the translation in
//     "<input>.nodemappings" ("<name> <internal>" per line).
//   * dagP_partition_from_dgraph fills parts[1..nVrtx], indexed by internal id.
//   => part(node) = parts[ nodemappings[node.GetGraphLocalId()] ].
//
//===----------------------------------------------------------------------===//

#include "MinCutFormation.h"

#include "GCNSubtarget.h"
#include "NodeRegInfo.h"
#include "SIRegisterInfo.h"
#include "ScheduleGraph.h"
#include "SubgraphInfo.h"

#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/SmallString.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/ADT/Twine.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/FileSystem.h"
#include "llvm/Support/raw_ostream.h"

#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

// dagP is C. dagP.h is extern "C"-guarded, but dgraph.h / option.h are not, so
// wrap all three. Included last so dagP's macros don't leak into the LLVM
// headers above.
extern "C" {
#include "dagP.h"
#include "dgraph.h"
#include "option.h"
}

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// Subgraphs smaller than this are dropped (proxy overhead outweighs the
// benefit), matching SubgraphFormation's EmitIfLargeEnough.
constexpr int kMinSubgraphSize = 2;

// Edge weights handed to dagP. dagP minimizes the total weight of cut edges,
// and it requires every weight to be positive: internally it treats a node's
// weighted edge-count to a part being zero as "no neighbor in that part," and
// relies on that for both its refinement heap and its acyclicity test. A
// zero-weight edge is invisible to that count, which corrupts the heap (dagP
// aborts) and can fool the acyclicity check. So every strong edge gets a
// positive weight. Data edges are the real objective (a register-pressure
// proxy) and get a large weight; non-data strong edges exist only to enforce
// acyclicity and get weight 1, so they break ties but never outweigh keeping a
// data edge uncut. ecType is 64-bit (long long) in dagP, so there is no
// overflow risk at these magnitudes.
constexpr int kDataEdgeWeight = 1000;
constexpr int kNonDataEdgeWeight = 1;

// The region's real instruction nodes (excludes entry/exit sentinels; no
// proxies exist at formation time). Pointers stay valid: nodes_ has reserved
// capacity, so the later InsertSubgraphProxies won't reallocate.
SmallVector<ScheduleNode *, 64> CollectRealNodes(ScheduleGraph &graph) {
  SmallVector<ScheduleNode *, 64> real_nodes;
  for (ScheduleNode &node : graph.Nodes()) {
    if (node.IsRealInstruction()) {
      real_nodes.push_back(&node);
    }
  }
  return real_nodes;
}

// Builds the graph that MinCutCost::kDependencies cuts. Every
// strong edge between two real nodes is included so acyclicity is enforced over
// all of them. Data edges (the cut objective) carry kDataEdgeWeight; non-data
// strong edges, present only for acyclicity, carry kNonDataEdgeWeight. All
// weights are positive (see the constants above for why).
CutGraph BuildDependencyCutGraph(ArrayRef<ScheduleNode *> real_nodes) {
  // Every instruction counts the same towards the size of a part.
  constexpr int kNodeWeight = 1;

  CutGraph cut_graph;
  for (const ScheduleNode *n : real_nodes) {
    cut_graph.node_ids_and_weights.push_back(
        {n->GetGraphLocalId(), kNodeWeight});

    // Collapse multi-edges between the same ordered pair (e.g. a data edge
    // plus an anti/output edge to the same successor) into a single edge:
    // dagP requires a simple graph and corrupts its heaps on duplicates. The
    // collapsed weight is the SUM of the parallel edges' weights, so the
    // simple-graph cut cost matches the true multigraph cut cost (each data
    // dependency crossing a boundary is another value live across it).
    for (const ScheduleEdge &e : n->Successors()) {
      if (!e.IsStrongEdge() || !e.node_->IsRealInstruction() || e.node_ == n) {
        continue;
      }
      cut_graph.edge_to_weight[{n->GetGraphLocalId(),
                                e.node_->GetGraphLocalId()}] +=
          e.IsDataEdge() ? kDataEdgeWeight : kNonDataEdgeWeight;
    }
  }
  return cut_graph;
}

// Write `cut_graph` to `dot_path` in dagP .dot format.
void WriteDotFile(const CutGraph &cut_graph, StringRef dot_path) {
  std::error_code ec;
  raw_fd_ostream out(dot_path, ec, sys::fs::OF_Text);
  if (ec) {
    report_fatal_error(Twine("MinCutFormation: cannot open temp dot file '") +
                       dot_path + "': " + ec.message());
  }
  out << "digraph G {\n";
  // dagP's reader rejects an edge naming a node it hasn't seen declared, so
  // declare every node first.
  for (const auto &[id, weight] : cut_graph.node_ids_and_weights) {
    out << id << " [weight=" << weight << "];\n";
  }
  for (const auto &[edge, weight] : cut_graph.edge_to_weight) {
    out << edge.first << "->" << edge.second << " [weight=" << weight
        << "];\n";
  }
  out << "}\n";
}

// Partition the .dot at `dot` into `k` parts with dagP, in-process. Returns the
// part id of each vertex indexed by dagP internal id (result[1..nVrtx]; index 0
// unused). As a side effect dagP_read_graph writes "<dot>.nodemappings". All of
// dagP's C API + manual memory lives here. const_cast is safe: dagP reads the
// path / copies it.
std::vector<int> PartitionDotFile(const std::string &dot, int k,
                                  const MinCutSettings &settings) {
  MLGP_option opt;
  dagP_init_parameters(&opt, k);
  dagP_init_filename(&opt, const_cast<char *>(dot.c_str()));
  opt.ratio = settings.imbalance_ratio;
  opt.seed = settings.seed;
  opt.use_binary_input = 0; // don't create/read a .bin cache
  // dagP's default initial partitioner (IP_CONPAR, constraint partitioning)
  // routes through the undirected partitioner, which needs METIS/Scotch — not
  // linked here. dagP_init_parameters leaves the default in place (only the
  // rMLGP CLI parser swaps in a native fallback), so force dagP's native
  // greedy initial partitioner ourselves.
  opt.conpar = 0;
  opt.inipart = IP_GGG_TWO;

  dgraph G;
  dagP_read_graph(const_cast<char *>(dot.c_str()), &G, &opt);

  idxType *raw = static_cast<idxType *>(
      calloc(static_cast<size_t>(G.nVrtx) + 1, sizeof(idxType)));
  if (raw == nullptr) {
    report_fatal_error("MinCutFormation: parts allocation failed");
  }
  dagP_partition_from_dgraph(&G, &opt, raw);

  std::vector<int> parts(static_cast<size_t>(G.nVrtx) + 1, 0);
  for (idxType i = 1; i <= G.nVrtx; ++i) {
    parts[i] = static_cast<int>(raw[i]);
  }

  free(raw);
  dagP_free_graph(&G);
  dagP_free_option(&opt);
  return parts;
}

// Parse dagP's "<name> <internal>" lines into name(graph_local_id) -> internal.
std::map<int, int> ParseNodeMappings(const std::string &path) {
  std::ifstream in(path);
  if (!in) {
    report_fatal_error(Twine("MinCutFormation: cannot open '") + path + "'");
  }
  std::map<int, int> name_to_internal;
  int name, internal;
  while (in >> name >> internal) {
    name_to_internal[name] = internal;
  }
  return name_to_internal;
}

// Map each real node to its part (part(node) = parts[nodemappings[id]]), group
// by part, and build a SubgraphInfo per group, dropping singletons.
std::vector<std::unique_ptr<SubgraphInfo>>
BuildInfosFromPartition(ArrayRef<ScheduleNode *> real_nodes,
                        const std::map<int, int> &name_to_internal,
                        const std::vector<int> &parts) {
  std::map<int, SmallVector<ScheduleNode *, 16>> part_to_members;
  for (ScheduleNode *node : real_nodes) {
    auto it = name_to_internal.find(node->GetGraphLocalId());
    if (it == name_to_internal.end()) {
      report_fatal_error("MinCutFormation: node absent from nodemappings");
    }
    const int internal = it->second;
    if (internal < 1 || internal >= static_cast<int>(parts.size())) {
      report_fatal_error("MinCutFormation: internal id out of range");
    }
    part_to_members[parts[internal]].push_back(node);
  }

  std::vector<std::unique_ptr<SubgraphInfo>> infos;
  for (auto &kv : part_to_members) {
    if (static_cast<int>(kv.second.size()) < kMinSubgraphSize) {
      continue;
    }
    infos.push_back(std::make_unique<SubgraphInfo>(
        kv.second, "mincut_subgraph_" + std::to_string(kv.first)));
  }
  return infos;
}

// Weights for BuildRegisterCutGraph.
//
// A SIMD has 256 VGPRs and 800 SGPRs for its waves to share, so a VGPR is
// worth 800 / 256 = 3.125 SGPRs. The register table counts lanes, and a
// 32-bit register has 2, so a VGPR weighs 1000 and an SGPR 320.
constexpr int kVgprLaneWeight = 500;
constexpr int kSgprLaneWeight = 160;

// For edges that only keep the instructions in a legal order. dagP needs
// every weight to be positive.
constexpr int kOrderEdgeWeight = 1;

// dagP balances the parts by node weight. Only instructions should count, so
// the other nodes weigh next to nothing.
constexpr int kInstructionWeight = 1000;
constexpr int kOtherNodeWeight = 1;

// The writer and the readers of a value, as graph_local_ids.
using WriterAndReaders = std::pair<int, std::vector<int>>;

// Whether `node` is an instruction, not the region's entry or exit node.
bool IsInstruction(const ScheduleGraph &graph, const ScheduleNode *node) {
  return node->IsSchedulingUnit() && node != graph.GetEntryNode() &&
         node != graph.GetExitNode();
}

// Adds the region's instructions to `cut_graph`, and the edges that keep the
// nodes in a legal order. dagP only makes parts whose dependencies all point
// the same way, so these edges stop it from putting an instruction in an
// earlier part than something it depends on.
//
// None of these edges say anything about registers, so they all get the
// smallest weight. AddValueEdges adds the heavy ones.
//
// The entry and exit nodes stand for the code before and after the region, so
// every instruction has to come after the entry and before the exit. It's
// enough to connect the entry to the instructions that don't depend on any
// other, and the exit to the ones that no other depends on. The rest follows
// from the dependencies in between. For example, with A -> B -> C, we add entry
// -> A and C -> exit.
void AddInstructionsAndDependencies(const ScheduleGraph &graph,
                                    CutGraph &cut_graph) {
  const int entry_id = graph.GetEntryNode()->GetGraphLocalId();
  const int exit_id = graph.GetExitNode()->GetGraphLocalId();

  for (const ScheduleNode &node : graph.Nodes()) {
    if (!IsInstruction(graph, &node)) {
      continue;
    }

    // Each instruction weighs the same, so dagP makes parts with similar
    // numbers of instructions.
    const int id = node.GetGraphLocalId();
    cut_graph.node_ids_and_weights.push_back({id, kInstructionWeight});

    // Add an edge to each instruction that depends on this one. Weak edges are
    // only hints, so a legal order can ignore them.
    bool has_successor = false;
    for (const ScheduleEdge &edge : node.Successors()) {
      if (edge.IsStrongEdge() && IsInstruction(graph, edge.node_)) {
        const int successor_id = edge.node_->GetGraphLocalId();
        cut_graph.edge_to_weight[{id, successor_id}] = kOrderEdgeWeight;
        has_successor = true;
      }
    }

    // Nothing else makes the exit come after this instruction, so add an edge
    // that does. Otherwise, dagP could put the exit in an earlier part, next to
    // the writer of a live-out value. That value would then cost nothing,
    // though it needs its register until the end of the region.
    if (!has_successor) {
      cut_graph.edge_to_weight[{id, exit_id}] = kOrderEdgeWeight;
    }

    // Only check whether this instruction depends on another. The edge between
    // them is added when the loop gets to that other instruction.
    bool has_predecessor = false;
    for (const ScheduleEdge &edge : node.Predecessors()) {
      if (edge.IsStrongEdge() && IsInstruction(graph, edge.node_)) {
        has_predecessor = true;
      }
    }

    // No other instruction has to come before this one, so connect the entry.
    if (!has_predecessor) {
      cut_graph.edge_to_weight[{entry_id, id}] = kOrderEdgeWeight;
    }
  }
}

// For each value, lists the nodes that read it. The register table stores the
// opposite: for each node, the values it reads. For example, if nodes 4 and 7
// both read value 2, then the result maps 2 to {4, 7}.
//
// If the exit reads a value, it's the last node in the value's list.
std::map<int, std::vector<int>> MapValuesToReaders(const ScheduleGraph &graph) {
  const NodeRegInfoTable &table = graph.GetNodeRegInfoTable();
  std::map<int, std::vector<int>> value_id_to_readers;
  auto add_node_to_values_it_reads = [&](const ScheduleNode *node) {
    for (int value_id : table.GetForNode(node).values_read) {
      value_id_to_readers[value_id].push_back(node->GetGraphLocalId());
    }
  };
  for (const ScheduleNode &node : graph.Nodes()) {
    if (IsInstruction(graph, &node)) {
      add_node_to_values_it_reads(&node);
    }
  }

  // The exit reads every live-out value. Add it after all the instructions, so
  // a value is live-out exactly when the last node in its list is the exit.
  add_node_to_values_it_reads(graph.GetExitNode());
  return value_id_to_readers;
}

// Groups the values that have the same writer and the same readers, and adds up
// each group's weight. This only keeps the graph small: AddValueEdges needs an
// extra node for each value with several readers, and without groups, every
// lane of a register would get its own. The values of a group always cost
// something in the same cuts, so one edge with their total weight costs the
// same.
//
// For example, a 64-bit VGPR is four values, one per lane. If node 1 writes it
// and nodes 4 and 7 read all of it, the four are one group: writer 1, readers
// {4, 7}, weight 4 * 500 = 2000.
std::map<WriterAndReaders, int>
GroupValues(const ScheduleGraph &graph,
            const std::map<int, std::vector<int>> &value_id_to_readers) {
  const NodeRegInfoTable &table = graph.GetNodeRegInfoTable();
  const MachineRegisterInfo &mri = graph.GetMachineFunction().getRegInfo();
  const SIRegisterInfo &tri = *graph.GetSubtarget().getRegisterInfo();

  std::map<WriterAndReaders, int> writer_and_readers_to_weight;
  for (const auto &[value_id, readers] : value_id_to_readers) {
    const RegisterValue &value = table.GetValue(value_id);

    // A value is one lane of a register, so it weighs as much as a lane.
    const Register reg = table.GetRegisterLane(value.register_lane_id).reg;
    const bool is_sgpr = tri.isSGPRReg(mri, reg);
    const int value_weight = is_sgpr ? kSgprLaneWeight : kVgprLaneWeight;

    // A new group starts at weight 0.
    const WriterAndReaders group = {value.writer_graph_local_id, readers};
    writer_and_readers_to_weight[group] += value_weight;
  }
  return writer_and_readers_to_weight;
}

// Adds one heavy edge to `cut_graph` per group of values, from their writer to
// their last use. The last use is where their registers become free, so the
// group should cost something only if the writer and the last use are in
// different parts.
void AddValueEdges(
    const ScheduleGraph &graph,
    const std::map<WriterAndReaders, int> &writer_and_readers_to_weight,
    CutGraph &cut_graph) {
  const int entry_id = graph.GetEntryNode()->GetGraphLocalId();
  const int exit_id = graph.GetExitNode()->GetGraphLocalId();

  int next_last_use_id = graph.GetNumGraphLocalIds();
  for (const auto &[writer_and_readers, weight] :
       writer_and_readers_to_weight) {
    const auto &[writer, readers] = writer_and_readers;

    // The exit comes after every instruction, so for live-out values it's the
    // last use. A single reader is the last use too.
    int last_use = readers.back();
    const bool is_live_out = last_use == exit_id;

    if (writer == entry_id && is_live_out) {
      // These values need their registers for the whole region, wherever we
      // cut.
      continue;
    }

    if (!is_live_out && readers.size() > 1) {
      // Any of the readers could issue last. That depends on the schedule, and
      // there isn't one yet. So add a node that isn't an instruction, and
      // stands for the point where all of them have issued.
      //
      // Each reader gets an edge to it, and dependencies between two parts can
      // only point one way. So if even one reader is in a later part than the
      // writer, this node can't stay behind in the writer's part, and the heavy
      // edge below is cut. However many readers are in later parts, that's
      // still just one heavy edge.
      last_use = next_last_use_id++;
      cut_graph.node_ids_and_weights.push_back({last_use, kOtherNodeWeight});
      for (int reader : readers) {
        cut_graph.edge_to_weight[{reader, last_use}] = kOrderEdgeWeight;
      }
    }
    cut_graph.edge_to_weight[{writer, last_use}] += weight;
  }
}

} // namespace

CutGraph BuildRegisterCutGraph(const ScheduleGraph &graph) {
  CutGraph cut_graph;
  AddInstructionsAndDependencies(graph, cut_graph);

  const std::map<int, std::vector<int>> value_id_to_readers =
      MapValuesToReaders(graph);
  const std::map<WriterAndReaders, int> writer_and_readers_to_weight =
      GroupValues(graph, value_id_to_readers);
  AddValueEdges(graph, writer_and_readers_to_weight, cut_graph);

  const int entry_id = graph.GetEntryNode()->GetGraphLocalId();
  const int exit_id = graph.GetExitNode()->GetGraphLocalId();
  cut_graph.node_ids_and_weights.push_back({entry_id, kOtherNodeWeight});
  cut_graph.node_ids_and_weights.push_back({exit_id, kOtherNodeWeight});
  return cut_graph;
}

std::vector<std::unique_ptr<SubgraphInfo>>
BuildSubgraphInfosByMinCut(ScheduleGraph &graph,
                           const MinCutSettings &settings) {
  SmallVector<ScheduleNode *, 64> real_nodes = CollectRealNodes(graph);
  const int n = static_cast<int>(real_nodes.size());

  // k = ceil(n / target), clamped to max_parts when set. Skip regions too
  // small to yield 2+ subgraphs.
  int k = (n + settings.target_subgraph_size - 1) /
          settings.target_subgraph_size;
  if (settings.max_parts > 0 && k > settings.max_parts) {
    k = settings.max_parts;
  }
  if (k < 2) {
    return {};
  }

  SmallString<128> dot_path;
  if (std::error_code ec =
          sys::fs::createTemporaryFile("mincut", "dot", dot_path)) {
    report_fatal_error(Twine("MinCutFormation: createTemporaryFile failed: ") +
                       ec.message());
  }
  const std::string dot(dot_path.begin(), dot_path.end());

  const CutGraph cut_graph = settings.cost == MinCutCost::kRegisters
                                 ? BuildRegisterCutGraph(graph)
                                 : BuildDependencyCutGraph(real_nodes);
  WriteDotFile(cut_graph, dot);
  if (cut_graph.edge_to_weight.empty()) {
    // No strong edges among real nodes — nothing to cut, and dagP rejects an
    // empty edge set.
    sys::fs::remove(dot);
    return {};
  }

  const std::vector<int> parts = PartitionDotFile(dot, k, settings);
  const std::map<int, int> name_to_internal =
      ParseNodeMappings(dot + ".nodemappings");

  sys::fs::remove(dot);
  sys::fs::remove(dot + ".nodemappings");

  return BuildInfosFromPartition(real_nodes, name_to_internal, parts);
}

} // namespace hierarchical_scheduler
} // namespace llvm
