//===- MinCutFormation.h - dagP min-cut subgraph formation ---------------===//
//
// Subgraph formation by acyclic min-cut of the region's data-dependency
// DAG, computed in-process by the linked dagP partitioner. The MinCut()
// SubgraphFormationPolicy uses this; see MinCutFormation.cpp.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MINCUTFORMATION_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MINCUTFORMATION_H

#include <map>
#include <memory>
#include <utility>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleGraph;
struct SubgraphInfo;

/// What min-cut formation tries to keep low when it cuts a region into parts.
///   kDependencies - the number of dependencies between instructions in
///                   different parts, data dependencies above all. A value with
///                   five readers in other parts counts five times, whatever
///                   its size.
///   kRegisters    - the registers that hold values across the cuts. A value
///                   counts once, by its size, however many readers it has.
///                   Live-in and live-out values count too. See
///                   BuildRegisterCutGraph.
enum class MinCutCost { kDependencies, kRegisters };

/// Tunables for min-cut formation. Carried by the MinCut()
/// SubgraphFormationPolicy and passed to BuildSubgraphInfosByMinCut.
struct MinCutSettings {
  /// Number of parts requested from dagP is k = ceil(N / target_subgraph_size),
  /// where N is the count of real instruction nodes in the region.
  int target_subgraph_size = 24;
  /// Upper bound on k. 0 means uncapped (k is purely ceil(N/target_size)).
  /// A positive value clamps k = min(max_parts, ceil(N/target_size)) — used by
  /// the recursive variant to keep each level to at most this many subgraphs.
  int max_parts = 0;
  /// dagP imbalance ratio (--ratio): the cap on any single part's weight is
  /// imbalance_ratio * (total_weight / k), i.e. how far a part may exceed the
  /// even share. 1.0 forces even sizes; higher lets dagP trade balance for a
  /// smaller data-edge cut. 1.5 is a middle ground.
  float imbalance_ratio = 1.5f;
  /// dagP RNG seed. A fixed nonzero value gives reproducible partitions
  /// (dagP treats seed 0 as "seed from time()").
  int seed = 1;
  /// What a cut costs.
  MinCutCost cost = MinCutCost::kDependencies;
};

/// A weighted graph for dagP to cut into parts. dagP looks for the parts with
/// the lowest total weight of edges between them.
struct CutGraph {
  /// The id and weight of each node. The weights decide how big a part is.
  std::vector<std::pair<int, int>> node_ids_and_weights;
  /// (from node id, to node id) -> weight.
  std::map<std::pair<int, int>, int> edge_to_weight;
};

/// Builds the graph that MinCutCost::kRegisters cuts. The weight of the edges
/// between two parts says how many registers hold values that pass from one to
/// the other.
///
/// Instructions keep their graph_local_ids, and the region's entry and exit
/// nodes are included. A value needs its register until its last reader has
/// issued, so each value gets one heavy edge, from the node that writes it to
/// its last reader. If those two are in different parts, the value costs its
/// register size, once.
///
/// If a value has several readers, the schedule decides which one is last, and
/// there's no schedule yet. So we add a node that stands for the point where
/// all the readers have issued. For example, suppose W writes a VGPR that R1
/// and R2 read:
///
///   W ---1000--> last use
///   W --1--> R1 --1--> last use
///   W --1--> R2 --1--> last use
///
/// dagP only makes parts whose dependencies all point the same way. Suppose W
/// is in part A, and A comes before part B. If R1 or R2 is in B, then the last
/// use has to be in B too, because the edge from that reader can't point back
/// to A. The heavy edge then goes from A to B, and the value costs 1000. The
/// edges of weight 1 are only there to keep the nodes in a legal order.
///
/// The entry node writes the live-in values, and the exit node is the last
/// reader of the live-out ones. A value that is both needs its register for the
/// whole region wherever we cut, so it's left out.
///
/// Others have added extra nodes for similar reasons.
///
/// To count a value once when cutting a graph:
///   - Lawler, "Cutsets and Partitions of Hypergraphs", Networks 3, 1973. Extra
///     nodes make a connection between several nodes cost the same wherever
///     it's cut.
///   - Dai, Huang, Li and Harrison, "Automatically Partitioning Packet
///     Processing Applications for Pipelined Architectures", PLDI 2005, and US
///     patent 7793276 by the same authors and Seed. They cut a program into
///     pipeline stages. In the patent, each variable gets a node between its
///     writer and its readers, so sending it to later stages counts once.
///
/// To stand for the point after all of a value's readers, without cutting:
///   - Touati and Eisenbeis, "Early Control of Register Pressure for Software
///     Pipelined Loops", CC 2003. They call it a killing task: it comes after
///     all of a value's readers, and marks when its register becomes free.
///   - Leiserson and Saxe, "Retiming Synchronous Circuitry", Algorithmica 6,
///     1991, section 8. A dummy vertex after a signal's readers makes registers
///     that the readers can share count only once.
CutGraph BuildRegisterCutGraph(const ScheduleGraph &graph);

/// Partition the region's data-dependency DAG by acyclic min-cut (dagP, called
/// in-process) using `settings`, and return the resulting SubgraphInfos. This
/// is the min-cut analogue of BuildSubgraphInfos: FormSubgraphs calls it for
/// the MinCut() policy and owns the shared tail — the DumpSubgraphDag hook,
/// InsertSubgraphProxies, and the re-derive.
///
/// Returns an empty vector for regions too small to yield two or more
/// subgraphs, or with no strong edges among real nodes.
std::vector<std::unique_ptr<SubgraphInfo>>
BuildSubgraphInfosByMinCut(ScheduleGraph &graph, const MinCutSettings &settings);

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MINCUTFORMATION_H
