package pl.siarko.sketch.render;

import pl.siarko.sketch.util.topo.Graph;
import pl.siarko.sketch.util.topo.Node;
import processing.core.PApplet;

import java.util.*;

public class RenderQueue {

    private PApplet sketch;

    private LinkedHashMap<String, IRenderJob> queue = new LinkedHashMap<>();

    public RenderQueue(PApplet sketch) {
        this.sketch = sketch;
    }

    public void addJob(IRenderJob job) {
        this.queue.put(job.getClass().getName(), job);
        this.sortJobs();
    }

    private void sortJobs() {
        Graph<IRenderJob> dependencyGraph = this.createDependencyGraph();
        List<IRenderJob> classes = Graph.topologicalSort(dependencyGraph);
        LinkedHashMap<String, IRenderJob> sortedMap = new LinkedHashMap<>();
        for (IRenderJob job : classes) {
            sortedMap.put(job.getClass().getName(), job);
        }
        this.queue = sortedMap;
    }

    private Graph<IRenderJob> createDependencyGraph() {
        Graph<IRenderJob> graph = new Graph<>();

        for (Map.Entry<String, IRenderJob> entry : this.queue.entrySet()) {
            Node<IRenderJob> node = new Node<>(entry.getValue());
            for (Class<?> dependency : entry.getValue().getRenderDependencies()) {
                node.addNeighbor(this.queue.get(dependency.getName()));
            }
            graph.addNode(node);
        }

        return graph;
    }

    public void dispatch() {
        for (Map.Entry<String, IRenderJob> entry : this.queue.entrySet()) {
            entry.getValue().render(this.sketch);
        }
    }
}
