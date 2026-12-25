"""Check the tier constraints dumped by llc in this test's output directory."""

import json
import sys
from itertools import product
from pathlib import Path


def read_edges(graph):
    # Cloning changes the node IDs. Match instructions by their full text,
    # including operands, so two loads with the same opcode stay distinct.
    elements = graph["elements"]
    instructions = {}
    for node in elements["nodes"]:
        data = node["data"]
        if data["kind"] != "sentinel":
            instructions[data["id"]] = data["detail"].split("] ", 1)[1].strip()

    edges = set()
    for edge in elements["edges"]:
        data = edge["data"]
        if data["kind"] == "memory_tier":
            pair = instructions[data["source"]], instructions[data["target"]]
            if pair in edges:
                sys.exit(f"Duplicate tier edge: {pair}")
            edges.add(pair)
    return edges


def check_transfer(graphs):
    partitions = sorted(graph["meta"]["num_subgraphs"] for graph in graphs)
    if partitions != [3, 4]:
        sys.exit(f"Expected graphs with 3 and 4 subgraphs, got {partitions}")

    first, second = map(read_edges, graphs)
    if first != second:
        sys.exit(f"Tier edges present in only one graph: {first ^ second}")
    if len(first) != 25:
        sys.exit(f"Expected 25 tier edges in each graph, got {len(first)}")

    schedule = json.loads(Path("memory_viz/indexstores_4.json").read_text())
    rows = schedule["blocks"][0]["regions"][0]["rows"]
    positions = {row["text"].strip(): i for i, row in enumerate(rows)}
    for before, after in first:
        if positions[before] >= positions[after]:
            sys.exit(f"Final schedule reversed tier edge: {before} -> {after}")


def check_consumers(graphs):
    if len(graphs) != 1:
        sys.exit(f"Expected one occupancy trial, got {len(graphs)}")

    graph = graphs[0]
    nodes = [node["data"] for node in graph["elements"]["nodes"]]
    loads = [n["id"] for n in nodes if n["label"].startswith("GLOBAL_LOAD")]
    adds = [n["id"] for n in nodes if n["label"].startswith("V_ADD")]
    if len(loads) != 6 or len(adds) != 3:
        sys.exit(f"Expected six loads and three adds, got {len(loads)} and {len(adds)}")

    edges = [edge["data"] for edge in graph["elements"]["edges"]]
    pairs = sorted((e["source"], e["target"]) for e in edges if e["kind"] == "memory_tier")
    if pairs != sorted(product(loads, adds)):
        sys.exit(f"Expected a tier edge from every load to every add, got {pairs}")


dumps = Path("subgraph_dags/whole_kernel").glob("*.json")
graphs = [json.loads(path.read_text()) for path in dumps]
{"transfer": check_transfer, "consumers": check_consumers}[sys.argv[1]](graphs)
