package pl.siarko.sketch.util.topo;

import java.util.ArrayList;
import java.util.List;

public class Node<T> {
    private T id;
    private List<T> neighbors;

    public Node(T id) {
        this.id = id;
        this.neighbors = new ArrayList<>();
    }

    public void addNeighbor(T e) {
        this.neighbors.add(e);
    }

    public T getId() {
        return id;
    }

    public List<T> getNeighbors() {
        return neighbors;
    }

    @Override
    public String toString() {
        return "Node{" +
                "id=" + id +
                ", neighbors=" + neighbors +
                "}"+ "\n";
    }
}