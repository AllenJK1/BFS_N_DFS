#include <unistd.h>

// FUrhter updated to match DFS.cpp file naming so that related logic is transferrable and more consistent (this was a mistake in file uploads )

using NodeId = unsigned int;
using Distance = unsigned int;
using Count = decltype(sizeof(0));
using EdgeIndex = Count;

inline constexpr NodeId no_node = static_cast<NodeId>(-1);
inline constexpr EdgeIndex no_edge = static_cast<EdgeIndex>(-1);
inline constexpr Distance unreachable = static_cast<Distance>(-1);

enum class Status
{
    ok,
    node_out_of_range,
    edge_capacity_exceeded,
    frontier_exhausted,
    destination_unreachable,
};

template <typename Visitor>
concept NodeVisitor = requires(Visitor visitor, NodeId node) { visitor(node); };

template <typename Element, Count capacity>
class RingQueue
{
    static_assert(capacity > 0, "a queue must be able to hold at least one element");

public:
    constexpr bool empty() const { return size_ == 0; }
    constexpr bool full() const { return size_ == capacity; }

    constexpr Status enqueue(Element element)
    {
        if (full())
        {
            return Status::frontier_exhausted;
        }
        storage_[back_index()] = element;
        ++size_;
        return Status::ok;
    }

    constexpr bool dequeue(Element& out)
    {
        if (empty())
        {
            return false;
        }
        out = storage_[front_];
        front_ = (front_ + 1) % capacity;
        --size_;
        return true;
    }

private:
    constexpr Count back_index() const
    {
        return (front_ + size_) % capacity;
    }

    Element storage_[capacity]{};
    Count front_ = 0;
    Count size_ = 0;
};

template <Count node_count, Count edge_capacity>
class Graph
{
    static_assert(node_count > 0, "a graph needs at least one node");
    static_assert(node_count < no_node, "node count must leave room for the no_node sentinel");

public:
    constexpr Graph()
    {
        for (Count node = 0; node < node_count; ++node)
        {
            first_edge_[node] = no_edge;
            last_edge_[node] = no_edge;
        }
    }

    static constexpr bool contains(NodeId node)
    {
        return node < node_count;
    }

    constexpr Status add_directed_edge(NodeId from, NodeId to)
    {
        if (!contains(from) || !contains(to))
        {
            return Status::node_out_of_range;
        }
        if (edge_count_ == edge_capacity)
        {
            return Status::edge_capacity_exceeded;
        }
        store_edge(from, to);
        return Status::ok;
    }

    constexpr Status add_undirected_edge(NodeId a, NodeId b)
    {
        if (!contains(a) || !contains(b))
        {
            return Status::node_out_of_range;
        }
        if (edge_count_ + 2 > edge_capacity)
        {
            return Status::edge_capacity_exceeded;
        }
        store_edge(a, b);
        store_edge(b, a);
        return Status::ok;
    }

    template <NodeVisitor Visitor>
    constexpr void for_each_neighbor(NodeId node, Visitor&& visitor) const
    {
        for (EdgeIndex edge = first_edge_[node]; edge != no_edge; edge = next_edge_[edge])
        {
            visitor(target_[edge]);
        }
    }

private:
    constexpr void store_edge(NodeId from, NodeId to)
    {
        const EdgeIndex edge = edge_count_++;
        target_[edge] = to;
        next_edge_[edge] = no_edge;
        attach_to_adjacency_list(from, edge);
    }

    constexpr void attach_to_adjacency_list(NodeId from, EdgeIndex edge)
    {
        if (first_edge_[from] == no_edge)
        {
            first_edge_[from] = edge;
        }
        else
        {
            next_edge_[last_edge_[from]] = edge;
        }
        last_edge_[from] = edge;
    }

    EdgeIndex first_edge_[node_count]{};
    EdgeIndex last_edge_[node_count]{};
    NodeId target_[edge_capacity]{};
    EdgeIndex next_edge_[edge_capacity]{};
    Count edge_count_ = 0;
};

template <Count node_count>
struct TraversalResult
{
    Distance distance[node_count]{};
    NodeId parent[node_count]{};
    NodeId visit_order[node_count]{};
    Count visited_count = 0;
};

template <Count node_count>
struct Path
{
    NodeId nodes[node_count]{};
    Count length = 0;
};

template <Count node_count, Count edge_capacity>
class BreadthFirstSearch
{
public:
    using GraphType = Graph<node_count, edge_capacity>;
    using Frontier = RingQueue<NodeId, node_count>;

    constexpr explicit BreadthFirstSearch(const GraphType& graph) : graph_(graph)
    {
        reset_result();
    }

    constexpr Status traverse_from(NodeId start_node)
    {
        if (!GraphType::contains(start_node))
        {
            return Status::node_out_of_range;
        }
        reset_result();

        Frontier frontier;
        Status status = discover(start_node, no_node, 0, frontier);

        NodeId current = no_node;
        while (status == Status::ok && frontier.dequeue(current))
        {
            record_visit(current);
            status = expand(current, frontier);
        }
        return status;
    }

    constexpr Status shortest_path_to(NodeId destination, Path<node_count>& path) const
    {
        if (!GraphType::contains(destination))
        {
            return Status::node_out_of_range;
        }
        if (is_undiscovered(destination))
        {
            return Status::destination_unreachable;
        }
        trace_ancestry_of(destination, path);
        reverse_path(path);
        return Status::ok;
    }

    constexpr const TraversalResult<node_count>& result() const
    {
        return result_;
    }

private:
    constexpr void reset_result()
    {
        for (Count node = 0; node < node_count; ++node)
        {
            result_.distance[node] = unreachable;
            result_.parent[node] = no_node;
            result_.visit_order[node] = no_node;
        }
        result_.visited_count = 0;
    }

    constexpr bool is_undiscovered(NodeId node) const
    {
        return result_.distance[node] == unreachable;
    }

    constexpr Status discover(NodeId node, NodeId discovered_from, Distance distance,
                              Frontier& frontier)
    {
        result_.distance[node] = distance;
        result_.parent[node] = discovered_from;
        return frontier.enqueue(node);
    }

    constexpr void record_visit(NodeId node)
    {
        result_.visit_order[result_.visited_count++] = node;
    }

    constexpr Status expand(NodeId current, Frontier& frontier)
    {
        Status status = Status::ok;
        const Distance neighbor_distance = result_.distance[current] + 1;

        graph_.for_each_neighbor(current, [&](NodeId neighbor)
        {
            if (status != Status::ok || !is_undiscovered(neighbor))
            {
                return;
            }
            status = discover(neighbor, current, neighbor_distance, frontier);
        });
        return status;
    }

    constexpr void trace_ancestry_of(NodeId destination, Path<node_count>& path) const
    {
        path.length = 0;
        for (NodeId step = destination; step != no_node; step = result_.parent[step])
        {
            path.nodes[path.length++] = step;
        }
    }

    static constexpr void reverse_path(Path<node_count>& path)
    {
        Count left = 0;
        Count right = path.length - 1;
        while (left < right)
        {
            const NodeId held = path.nodes[left];
            path.nodes[left] = path.nodes[right];
            path.nodes[right] = held;
            ++left;
            --right;
        }
    }

    const GraphType& graph_;
    TraversalResult<node_count> result_{};
};

inline constexpr Count reference_node_count = 8;
inline constexpr Count reference_edge_capacity = 16;
inline constexpr NodeId reference_start = 0;
inline constexpr NodeId reference_destination = 7;

using ReferenceGraph = Graph<reference_node_count, reference_edge_capacity>;
using ReferenceSearch = BreadthFirstSearch<reference_node_count, reference_edge_capacity>;
using ReferencePath = Path<reference_node_count>;

constexpr ReferenceGraph make_reference_graph()
{
    ReferenceGraph graph;
    graph.add_undirected_edge(0, 1);
    graph.add_undirected_edge(0, 2);
    graph.add_undirected_edge(1, 3);
    graph.add_undirected_edge(1, 4);
    graph.add_undirected_edge(2, 5);
    graph.add_undirected_edge(4, 6);
    graph.add_undirected_edge(5, 6);
    graph.add_undirected_edge(6, 7);
    return graph;
}

constexpr bool verify_reference_traversal()
{
    const ReferenceGraph graph = make_reference_graph();
    ReferenceSearch search{graph};
    if (search.traverse_from(reference_start) != Status::ok)
    {
        return false;
    }

    const auto& result = search.result();
    const Distance expected_distance[reference_node_count] = {0, 1, 1, 2, 2, 2, 3, 4};
    const NodeId expected_visit_order[reference_node_count] = {0, 1, 2, 3, 4, 5, 6, 7};

    if (result.visited_count != reference_node_count)
    {
        return false;
    }
    for (Count node = 0; node < reference_node_count; ++node)
    {
        if (result.distance[node] != expected_distance[node]) return false;
        if (result.visit_order[node] != expected_visit_order[node]) return false;
    }

    ReferencePath path;
    if (search.shortest_path_to(reference_destination, path) != Status::ok)
    {
        return false;
    }
    const NodeId expected_path[] = {0, 1, 4, 6, 7};
    if (path.length != 5)
    {
        return false;
    }
    for (Count step = 0; step < path.length; ++step)
    {
        if (path.nodes[step] != expected_path[step]) return false;
    }
    return true;
}

static_assert(verify_reference_traversal(),
              "BFS must produce level order and the shortest path");

inline void write_to_stdout(const char* bytes, Count length)
{
    [[maybe_unused]] const auto written = ::write(STDOUT_FILENO, bytes, length);
}

inline void print_text(const char* characters)
{
    Count length = 0;
    while (characters[length] != '\0')
    {
        ++length;
    }
    write_to_stdout(characters, length);
}

inline void print_number(unsigned int value)
{
    char reversed_digits[10];
    Count digit_count = 0;
    do
    {
        reversed_digits[digit_count++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value != 0);

    char digits[10];
    for (Count index = 0; index < digit_count; ++index)
    {
        digits[index] = reversed_digits[digit_count - 1 - index];
    }
    write_to_stdout(digits, digit_count);
}

inline void report_visit_order(const ReferenceSearch& search)
{
    const auto& result = search.result();
    print_text("visit order:");
    for (Count index = 0; index < result.visited_count; ++index)
    {
        print_text(" ");
        print_number(result.visit_order[index]);
    }
    print_text("\n");
}

inline void report_distances(const ReferenceSearch& search)
{
    const auto& result = search.result();
    for (Count node = 0; node < reference_node_count; ++node)
    {
        print_text("distance to ");
        print_number(static_cast<unsigned int>(node));
        print_text(": ");
        if (result.distance[node] == unreachable)
        {
            print_text("unreachable");
        }
        else
        {
            print_number(result.distance[node]);
        }
        print_text("\n");
    }
}

inline void report_shortest_path(const ReferencePath& path)
{
    print_text("shortest path:");
    for (Count step = 0; step < path.length; ++step)
    {
        print_text(step == 0 ? " " : " -> ");
        print_number(path.nodes[step]);
    }
    print_text("\n");
}

int main()
{
    const ReferenceGraph graph = make_reference_graph();
    ReferenceSearch search{graph};

    if (search.traverse_from(reference_start) != Status::ok)
    {
        return 1;
    }

    ReferencePath path;
    if (search.shortest_path_to(reference_destination, path) != Status::ok)
    {
        return 2;
    }

    report_visit_order(search);
    report_distances(search);
    report_shortest_path(path);
    return 0;
}
