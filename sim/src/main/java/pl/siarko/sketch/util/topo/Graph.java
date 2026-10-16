package pl.siarko.sketch.util.topo;

import java.util.*;

public class Graph<T> {
    private List<Node<T>> nodes;

    public Graph() {
        this.nodes = new ArrayList<>();
    }

    public Graph(List<Node<T>> nodes) {
        this.nodes = nodes;
    }

    public void addNode(Node<T> e) {
        this.nodes.add(e);
    }

    public List<Node<T>> getNodes() {
        return nodes;
    }

    public Node<T> getNode(T searchId) {
        for (Node<T> node:this.getNodes()) {
            if (node.getId().equals(searchId)) {
                return node;
            }
        }
        return null;
    }

    public int getSize() {
        return this.nodes.size();
    }

    @Override
    public String toString() {
        return "Graph{" +
                "nodes=" + nodes +
                "}";
    }

    public static <T> List<T> topologicalSort(Graph<T> graph){
        // Fetching the number of nodes in the graph
        int V = graph.getSize();

        // List where we'll be storing the topological order
        List<T> order = new ArrayList<> ();

        // Map which indicates if a node is visited (has been processed by the algorithm)
        Map<T, Boolean> visited = new HashMap<>();
        for (Node<T> tmp: graph.getNodes())
            visited.put(tmp.getId(), false);

        // We go through the nodes using black magic
        for (Node<T> tmp: graph.getNodes()) {
            if (!visited.get(tmp.getId()))
                blackMagic(graph, tmp.getId(), visited, order);
        }

        // We reverse the order we constructed to get the
        // proper toposorting
        //Collections.reverse(order);
        return order;
    }

    private static <T> void blackMagic(Graph<T> g, T v, Map<T, Boolean> visited, List<T> order) {
        // Mark the current node as visited
        visited.replace(v, true);

        // We reuse the algorithm on all adjacent nodes to the current node
        for (T neighborId: g.getNode(v).getNeighbors()) {
            if (!visited.get(neighborId))
                blackMagic(g, neighborId, visited, order);
        }

        // Put the current node in the array
        order.add(v);
    }
}