#include <unistd.h>

using NodeId = unsigned int;
using Timestamp = unsigned int;
using Count = decltype(sizeof(0));
using EdgeIndex = Count;

inline constexpr NodeId no_node = static_cast<NodeId>(-1);
inline constexpr EdgeIndex no_edge = static_cast<EdgeIndex>(-1);
inline constexpr Timestamp unstamped = static_cast<Timestamp>(-1);

enum class Status
{
    ok,
    node_out_of_range,
    edge_capacity_exceeded,
    stack_exhausted,
    destination_unreachable,
};

template <typename Element, Count capacity>
class FixedStack
{
    static_assert(capacity > 0, "a stack must be able to hold at least one element");

public:
    constexpr bool empty() const { return size_ == 0; }
    constexpr bool full() const { return size_ == capacity; }

    constexpr Status push(Element element)
    {
        if (full())
        {
            return Status::stack_exhausted;
        }
        storage_[size_] = element;
        ++size_;
        return Status::ok;
    }

    constexpr Element* top()
    {
        if (empty())
        {
            return nullptr;
        }
        return &storage_[size_ - 1];
    }

    constexpr bool pop()
    {
        if (empty())
        {
            return false;
        }
        --size_;
        return true;
    }

private:
    Element storage_[capacity]{};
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

    constexpr EdgeIndex first_outgoing_edge(NodeId node) const
    {
        return first_edge_[node];
    }

    constexpr EdgeIndex next_outgoing_edge(EdgeIndex edge) const
    {
        return next_edge_[edge];
    }

    constexpr NodeId edge_target(EdgeIndex edge) const
    {
        return target_[edge];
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
    Timestamp discovered_at[node_count]{};
    Timestamp finished_at[node_count]{};
    NodeId parent[node_count]{};
    NodeId discovery_order[node_count]{};
    NodeId finish_order[node_count]{};
    Count discovered_count = 0;
    Count finished_count = 0;
};

template <Count node_count>
struct Path
{
    NodeId nodes[node_count]{};
    Count length = 0;
};

template <Count node_count, Count edge_capacity>
class DepthFirstSearch
{
    struct ExplorationFrame
    {
        NodeId node;
        EdgeIndex pending_edge;
    };

    using ExplorationStack = FixedStack<ExplorationFrame, node_count>;

public:
    using GraphType = Graph<node_count, edge_capacity>;

    constexpr explicit DepthFirstSearch(const GraphType& graph) : graph_(graph)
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

        ExplorationStack stack;
        Status status = discover(start_node, no_node, stack);

        ExplorationFrame* frame = stack.top();
        while (status == Status::ok && frame != nullptr)
        {
            status = explore_next_edge(*frame, stack);
            frame = stack.top();
        }
        return status;
    }

    constexpr Status tree_path_to(NodeId destination, Path<node_count>& path) const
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
            result_.discovered_at[node] = unstamped;
            result_.finished_at[node] = unstamped;
            result_.parent[node] = no_node;
            result_.discovery_order[node] = no_node;
            result_.finish_order[node] = no_node;
        }
        result_.discovered_count = 0;
        result_.finished_count = 0;
        clock_ = 0;
    }

    constexpr bool is_undiscovered(NodeId node) const
    {
        return result_.discovered_at[node] == unstamped;
    }

    constexpr Status discover(NodeId node, NodeId discovered_from, ExplorationStack& stack)
    {
        result_.discovered_at[node] = clock_++;
        result_.parent[node] = discovered_from;
        result_.discovery_order[result_.discovered_count++] = node;
        return stack.push(ExplorationFrame{node, graph_.first_outgoing_edge(node)});
    }

    constexpr void finish(NodeId node)
    {
        result_.finished_at[node] = clock_++;
        result_.finish_order[result_.finished_count++] = node;
    }

    constexpr Status explore_next_edge(ExplorationFrame& frame, ExplorationStack& stack)
    {
        if (frame.pending_edge == no_edge)
        {
            finish(frame.node);
            stack.pop();
            return Status::ok;
        }

        const NodeId current = frame.node;
        const NodeId neighbor = graph_.edge_target(frame.pending_edge);
        frame.pending_edge = graph_.next_outgoing_edge(frame.pending_edge);

        if (!is_undiscovered(neighbor))
        {
            return Status::ok;
        }
        return discover(neighbor, current, stack);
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
    Timestamp clock_ = 0;
};

inline constexpr Count reference_node_count = 8;
inline constexpr Count reference_edge_capacity = 16;
inline constexpr NodeId reference_start = 0;
inline constexpr NodeId reference_destination = 2;

using ReferenceGraph = Graph<reference_node_count, reference_edge_capacity>;
using ReferenceSearch = DepthFirstSearch<reference_node_count, reference_edge_capacity>;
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
    const NodeId expected_discovery_order[reference_node_count] = {0, 1, 3, 4, 6, 5, 2, 7};
    const NodeId expected_finish_order[reference_node_count] = {3, 2, 5, 7, 6, 4, 1, 0};
    const Timestamp expected_discovered_at[reference_node_count] = {0, 1, 7, 2, 4, 6, 5, 10};
    const Timestamp expected_finished_at[reference_node_count] = {15, 14, 8, 3, 13, 9, 12, 11};

    if (result.discovered_count != reference_node_count)
    {
        return false;
    }
    if (result.finished_count != reference_node_count)
    {
        return false;
    }
    for (Count index = 0; index < reference_node_count; ++index)
    {
        if (result.discovery_order[index] != expected_discovery_order[index]) return false;
        if (result.finish_order[index] != expected_finish_order[index]) return false;
        if (result.discovered_at[index] != expected_discovered_at[index]) return false;
        if (result.finished_at[index] != expected_finished_at[index]) return false;
    }

    ReferencePath path;
    if (search.tree_path_to(reference_destination, path) != Status::ok)
    {
        return false;
    }
    const NodeId expected_path[] = {0, 1, 4, 6, 5, 2};
    if (path.length != 6)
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
              "DFS must dive before backtracking and stamp discovery and finish times");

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

inline void report_discovery_order(const ReferenceSearch& search)
{
    const auto& result = search.result();
    print_text("discovery order:");
    for (Count index = 0; index < result.discovered_count; ++index)
    {
        print_text(" ");
        print_number(result.discovery_order[index]);
    }
    print_text("\n");
}

inline void report_finish_order(const ReferenceSearch& search)
{
    const auto& result = search.result();
    print_text("finish order:");
    for (Count index = 0; index < result.finished_count; ++index)
    {
        print_text(" ");
        print_number(result.finish_order[index]);
    }
    print_text("\n");
}

inline void report_timestamps(const ReferenceSearch& search)
{
    const auto& result = search.result();
    for (Count node = 0; node < reference_node_count; ++node)
    {
        print_text("node ");
        print_number(static_cast<unsigned int>(node));
        print_text(": ");
        if (result.discovered_at[node] == unstamped)
        {
            print_text("never discovered");
        }
        else
        {
            print_text("discovered ");
            print_number(result.discovered_at[node]);
            print_text(", finished ");
            print_number(result.finished_at[node]);
        }
        print_text("\n");
    }
}

inline void report_tree_path(const ReferencePath& path)
{
    print_text("tree path:");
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
    if (search.tree_path_to(reference_destination, path) != Status::ok)
    {
        return 2;
    }

    report_discovery_order(search);
    report_finish_order(search);
    report_timestamps(search);
    report_tree_path(path);
    return 0;
}
