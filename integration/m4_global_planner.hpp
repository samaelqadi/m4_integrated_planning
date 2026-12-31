#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace m4 {
#ifdef M4_COUNT_OPS
struct OperationCounts { std::uint64_t install_calls=0; std::uint64_t node_validation=0; std::uint64_t edge_validation=0; std::uint64_t route_choices=0; std::uint64_t direct_edge_inspections=0; std::uint64_t target_checks=0; std::uint64_t search_calls=0; std::uint64_t search_edge_inspections=0; std::uint64_t relaxations=0; std::uint64_t scc_vertices=0; std::uint64_t scc_edges=0; std::uint64_t reverse_edge_inspections=0; std::uint64_t route_extraction=0; std::uint64_t route_refs=0; std::uint64_t place_lookups=0; std::uint64_t place_updates=0; };
#define M4_OP(field) (++ops_.field)
#else
#define M4_OP(field) ((void)0)
#endif

using NodeId = std::uint64_t;
using EdgeId = std::uint64_t;
using Revision = std::uint64_t;
using Weight = double;
static_assert(std::numeric_limits<Weight>::is_iec559 &&
              std::numeric_limits<Weight>::digits == 53 && sizeof(Weight) == 8,
              "IEEE binary64 required");
enum class Mobility { GROUND, AIR };
enum class Primitive { CRAWL_FORWARD, CRAWL_BACKWARD, TAKEOFF, FLY, LAND, ROTATE };
struct Pose { double x_m, y_m, z_m, yaw_rad; Mobility mobility_mode; };
struct Edge {
    EdgeId id;
    NodeId to;
    Weight weight;
    Primitive primitive;
    Revision edge_revision;
    std::int64_t validated_at_ns = 0;
};
// source_id is the enclosing row's node_id. Producer owns this adjacency view.
struct Node { NodeId id; Pose pose; std::vector<Edge> outgoing; };
enum class Execution { IN_PROGRESS, SUCCEEDED, FAILED, STOPPED_EARLY, CANCELLED, DEFERRED };
struct ExecutionState {
    std::string graph_id;
    Revision graph_version = 0;
    std::uint64_t state_sequence = 0;
    std::optional<std::uint64_t> execution_id;
    std::optional<EdgeId> edge_id;
    std::optional<Revision> edge_revision;
    std::optional<Execution> execution_status;
    std::optional<NodeId> confirmed_current_node_id;
    std::int64_t timestamp_ns = 0;
};
// Sole input. Producer supplies the full immutable view after atomic updates.
// This is a C++ view contract, not a ROS wire decoder.
struct WeightedGraph {
    std::string schema_version;
    std::string graph_id;
    Revision graph_version = 0;
    std::string coordinate_frame;
    std::int64_t timestamp_ns = 0;
    std::vector<Node> nodes;
    ExecutionState state;
    // Proposed: upstream attests agreed completion criteria for this revision.
    std::optional<Revision> verified_complete_revision;
};
struct EdgeRef { EdgeId edge_id; Revision edge_revision; };
struct Command {
    std::string graph_id;
    std::uint64_t execution_id = 0;
    std::vector<EdgeRef> movements; // Only first edge is authorized; suffix is advisory.
};
struct Cancellation { std::string graph_id; std::uint64_t execution_id; EdgeRef edge; };
enum class Status { MOVE, WAIT_EXECUTION, CANCEL, WAIT_GRAPH, NO_REACHABLE_TARGET,
                    UNRESOLVED, COMPLETE, INVALID_INPUT, COST_OVERFLOW, BUDGET };
struct Decision {
    Status status = Status::WAIT_GRAPH;
    std::optional<Command> command;
    std::optional<Cancellation> cancellation;
};
struct Traversal { Revision revision; EdgeId edge; Revision edge_revision; NodeId from, to; Weight weight; };

class Planner {
public:
    Planner() = default;
#ifdef M4_COUNT_OPS
    const OperationCounts& counts() const { return ops_; }
    std::vector<std::size_t> live_sizes() const {
        return {index_.size(),known_.size(),occupied_places_.size(),unoccupied_places_.size(),
                history_.size(),route_.size(),labels_.size(),failed_.size(),component_.size(),
                remaining_.size(),downstream_.size(),score_.size()};
    }
#endif
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    // Borrow the immutable, synchronized graph; do not apply deltas or copy geometry.
    // Serialized calls only. The producer keeps the view alive until replacement.
    bool install(const WeightedGraph& g) {
        M4_OP(install_calls);
        if (g.graph_id.empty() || g.schema_version.empty() || g.coordinate_frame.empty() ||
            g.state.graph_id != g.graph_id || g.state.graph_version > g.graph_version ||
            !valid_state(g.state)) return reject();
        const bool reset = !graph_id_.empty() && g.graph_id != graph_id_;
        if (reset && retired_ids_.count(g.graph_id)) return false;
        if (reset && pending_) {
            // Upstream must settle the old execution before switching namespaces.
            awaiting_reset_ = g.graph_id; invalidate(); request_cancel(); return false;
        }
        if (!reset && !graph_id_.empty() && g.graph_version < observed_revision_) return false;
        if (!reset && last_state_ && g.state.state_sequence < last_state_->state_sequence) return reject();
        if (!reset && last_state_ && g.state.state_sequence == last_state_->state_sequence &&
            !same_state(*last_state_, g.state)) return reject();
        const bool fresh = graph_id_.empty() || reset || !graph_ || g.graph_version != revision_;
        if (!reset) observed_revision_ = std::max(observed_revision_, g.graph_version);
        if (reset && awaiting_reset_ && g.graph_id != *awaiting_reset_) return reject();
        if (reset) {
            retired_ids_.insert(graph_id_); awaiting_reset_.reset(); last_state_.reset();
            known_.clear(); occupied_places_.clear(); unoccupied_places_.clear(); history_.clear(); current_.reset(); start_.reset(); failed_.clear(); total_ = 0.0;
        }
        if (fresh) {
            deferred_.clear();
            targets_.clear();
            invalidate();
            graph_id_ = g.graph_id; revision_ = observed_revision_ = g.graph_version;
            if (!validate(g)) return reject();
        } else if (g.nodes.size() != index_.size()) return reject();
        // Same-version adjacency ordering and contents are immutable upstream guarantees.
        graph_ = &g;
        const bool new_state = !last_state_ || g.state.state_sequence > last_state_->state_sequence;
        const auto& st = g.state;
        bool settled = false, arrived = false;
        bool expected_arrival = false;
        if (pending_) {
            const auto p = *pending_;
            const bool matches = st.execution_id && *st.execution_id == ticket_ && st.edge_id &&
                *st.edge_id == p.edge && st.edge_revision && *st.edge_revision == p.edge_revision &&
                st.graph_version >= p.revision;
            if (new_state && st.execution_id && *st.execution_id >= ticket_ && !matches) return reject();
            if (new_state && matches && st.execution_status && *st.execution_status != Execution::IN_PROGRESS) {
                arrived = *st.execution_status == Execution::SUCCEEDED;
                expected_arrival = arrived && st.confirmed_current_node_id == p.to;
                // The upstream result is authoritative; a successful edge may have been
                // removed before reporting arrival, with the robot re-anchored or unanchored.
                if (arrived) {
                    history_.push_back(p); known_[p.to] = true;
                    if (expected_arrival) occupy(pending_place_, p.to);
                    if (!fresh) {
                        const auto it = index_.find(p.to);
                        if (it != index_.end()) mark_visited(it->second);
                    }
                    if (total_) total_ = add(*total_, p.weight);
                } else {
                    // A completed local observation maneuver may return to its
                    // original confirmed anchor without traversing the native
                    // directed edge. This is a temporary deferral, not evidence
                    // that the same graph edge has physically failed.
                    if (*st.execution_status == Execution::DEFERRED ||
                        (*st.execution_status == Execution::STOPPED_EARLY && st.confirmed_current_node_id == p.from)) {
                        if (p.revision == revision_ || pending_valid()) deferred_.insert(p.edge);
                    } else if (!(observation_mode_ && cancel_requested_ && *st.execution_status == Execution::CANCELLED)) {
                        failed_[p.edge] = p.edge_revision;
                    }
                    coverage_valid_ = false;
                }
                settled = true; pending_.reset(); cancel_requested_ = false;
                decision_ = {};
                if (!fresh && arrived && st.confirmed_current_node_id == p.to) {
                    if (cursor_ < route_.size()) ++cursor_;
                } else { route_.clear(); cursor_ = 0; }
            }
        } else if (new_state && st.execution_id && *st.execution_id > ticket_) return reject();
        last_state_ = st;
        if (awaiting_reset_ && !reset) {
            invalidate(); if (pending_) request_cancel(); return false;
        }
        // Confirmed occupancy is supplied by upstream, not inferred from a route.
        // A null/missing anchor prohibits new dispatch; it is normal mid-execution.
        const auto previous = current_;
        current_ = st.confirmed_current_node_id;
        if (current_ && !index_.count(*current_)) current_.reset();
        if (current_) {
            if (!start_) start_ = current_;
            known_[*current_] = true;
            occupy(place(g.nodes[index_.at(*current_)].pose), *current_);
        }
        if (fresh) {
            visited_.assign(g.nodes.size(), false); candidates_ = 0;
            unoccupied_places_.clear();
            for (std::size_t i = 0; i < g.nodes.size(); ++i) {
                auto entry = known_.emplace(g.nodes[i].id, false);
                visited_[i] = entry.first->second; if (!visited_[i]) {
                    ++candidates_;
                    const auto location=place(g.nodes[i].pose);
                    M4_OP(place_lookups);
                    if (!occupied_places_.count(location)) unoccupied_places_.insert(location);
                }
            }
        } else if (current_) {
            const auto i = index_.at(*current_);
            mark_visited(i);
        }
        if (pending_) {
            if (current_ && *current_ != pending_->from) {
                coverage_valid_ = false; route_.clear(); cursor_ = 0;
            }
            if (cancel_requested_ || (fresh && !pending_valid())) request_cancel();
            else { decision_ = {}; decision_.status = Status::WAIT_EXECUTION; }
            return true;
        }
        if (!settled && previous != current_) { route_.clear(); cursor_ = 0; }
        if ((!expected_arrival && previous != current_) || (settled && !expected_arrival)) coverage_valid_ = false;
        if (!current_) { route_.clear(); cursor_ = 0; }
        decision_ = {};
        return true;
    }
    bool install(WeightedGraph&&) = delete;
    bool install(const WeightedGraph&&) = delete;
    // A supplied snapshot replaces legacy place exploration, including when empty.
    void observation_targets(std::unordered_set<NodeId> ids) {
        observation_mode_=true;
        targets_=std::move(ids);
        route_.clear(); cursor_=0; coverage_valid_=false;
        if (pending_) request_cancel();
    }
    void clear_deferred() {
        if (deferred_.empty()) return;
        deferred_.clear();
        route_.clear(); cursor_ = 0; coverage_valid_ = false;
    }
    bool has_deferred() const { return !deferred_.empty(); }
    const Decision& next(bool budget_exhausted=false) {
        if (pending_) {
            if (cancel_requested_) request_cancel();
            else { decision_ = {}; decision_.status = Status::WAIT_EXECUTION; }
            return decision_;
        }
        if (!graph_) return decision_;
        if (!current_) return stop(Status::WAIT_GRAPH);
        if (graph_->verified_complete_revision == revision_) return stop(Status::COMPLETE);
        if (budget_exhausted) return stop(Status::BUDGET);
        if (cursor_ == route_.size()) {
            if (observation_mode_ ? (targets_.empty() || targets_.count(*current_)) : unoccupied_places_.empty()) return stop(Status::UNRESOLVED);
            if (!select_route()) return stop(overflow_ ? Status::COST_OVERFLOW : Status::NO_REACHABLE_TARGET);
        }
        if (ticket_ == std::numeric_limits<std::uint64_t>::max()) return stop(Status::INVALID_INPUT);
        const auto& first = route_[cursor_]; const auto& edge = at(first);
        pending_ = Traversal{revision_, edge.id, edge.edge_revision, graph_->nodes[first.from].id, edge.to, edge.weight};
        pending_place_ = place(graph_->nodes[first.to].pose);
        decision_ = {}; decision_.command.emplace(); auto& cmd = *decision_.command;
        cmd.graph_id = graph_id_; cmd.execution_id = ++ticket_;
        cmd.movements.reserve(route_.size() - cursor_);
        for (std::size_t i = cursor_; i < route_.size(); ++i) {
            M4_OP(route_refs); const auto& e = at(route_[i]); cmd.movements.push_back({e.id, e.edge_revision});
        }
        decision_.status = Status::MOVE;
        return decision_;
    }
    std::optional<NodeId> current() const { return current_; }
    std::optional<NodeId> start() const { return start_; }
    bool was_visited(NodeId id) const { auto i = known_.find(id); return i != known_.end() && i->second; }
    const std::vector<Traversal>& history() const { return history_; }
    std::optional<Weight> total_weight() const { return total_; }
    std::size_t active_candidates() const { return candidates_; }
    std::size_t absent_unvisited() const {
        std::size_t count = 0;
        if (graph_) for (const auto& kv : known_) if (!kv.second && !index_.count(kv.first)) ++count;
        return count;
    }
private:
#ifdef M4_COUNT_OPS
    OperationCounts ops_;
#endif
    // A location is not a heading. Exact coordinates and mode preserve distinct
    // positions and flight states; no distance tolerance or pose merging.
    struct Place {
        double x, y, z; Mobility mode;
        bool operator==(const Place& o) const { return x==o.x && y==o.y && z==o.z && mode==o.mode; }
    };
    struct PlaceHash {
        std::size_t operator()(const Place& p) const {
            std::size_t h=0;
            for (double v : {p.x,p.y,p.z,static_cast<double>(p.mode)})
                h ^= std::hash<double>{}(v)+std::size_t(0x9e3779b9)+(h<<6)+(h>>2);
            return h;
        }
    };
    static Place place(const Pose& p) { return {p.x_m,p.y_m,p.z_m,p.mobility_mode}; }
    std::unordered_set<Place,PlaceHash> occupied_places_, unoccupied_places_;
    bool split_places_ = false;
    void occupy(const Place& p, NodeId id) {
        M4_OP(place_updates);
        if (!occupied_places_.insert(p).second) return;
        unoccupied_places_.erase(p);
        if (coverage_valid_ && !observation_mode_) {
            // An alias in another component can change the downstream score.
            const int c = component_[index_.at(id)];
            if (split_places_ || c < 0) coverage_valid_ = false;
            else --remaining_[c];
        }
    }
    Place pending_place_{};
    bool observation_mode_=false;
    std::unordered_set<NodeId> targets_;
    bool target(int v) {
        M4_OP(target_checks);
        if (observation_mode_) return targets_.count(graph_->nodes[v].id);
        if (!visited_[v]) M4_OP(place_lookups);
        return !visited_[v] && !occupied_places_.count(place(graph_->nodes[v].pose));
    }
    struct Step { int from, to; std::size_t slot; };
    struct Label { std::uint64_t epoch = 0; Weight cost; std::size_t slot; int parent, next; };
    const WeightedGraph* graph_ = nullptr;
    std::string graph_id_;
    Revision revision_ = 0, observed_revision_ = 0;
    std::unordered_set<std::string> retired_ids_;
    std::optional<std::string> awaiting_reset_;
    std::optional<ExecutionState> last_state_;
    std::unordered_map<NodeId, int> index_;
    std::unordered_map<NodeId, bool> known_;
    std::vector<bool> visited_;
    std::optional<NodeId> current_, start_;
    std::size_t candidates_ = 0;
    std::vector<Traversal> history_;
    std::optional<Weight> total_ = 0.0;
    std::vector<Step> route_;
    std::size_t cursor_ = 0;
    std::optional<Traversal> pending_;
    std::uint64_t ticket_ = 0, epoch_ = 0;
    std::vector<Label> labels_;
    std::unordered_map<EdgeId, Revision> failed_;
    std::unordered_set<EdgeId> deferred_;
    Decision decision_;
    bool overflow_ = false, cancel_requested_ = false;
    // Cache only reachability analysis, not another graph. Components are numbered sink-first.
    bool coverage_valid_ = false;
    std::vector<int> component_, remaining_, downstream_, score_;
    void mark_visited(int v) {
        if (visited_[v]) return;
        visited_[v] = true; --candidates_;
    }
    static std::optional<Weight> add(Weight a, Weight b) {
        if (std::min(a,b) > std::numeric_limits<Weight>::max() - std::max(a,b)) return std::nullopt;
        const Weight result = a + b;
        if (!std::isfinite(result)) return std::nullopt;
        return result;
    }
    static bool valid_pose(const Pose& p) {
        return std::isfinite(p.x_m) && std::isfinite(p.y_m) && std::isfinite(p.z_m) && std::isfinite(p.yaw_rad) &&
               (p.mobility_mode == Mobility::GROUND || p.mobility_mode == Mobility::AIR);
    }
    static bool valid_primitive(Primitive p) {
        switch (p) {
        case Primitive::CRAWL_FORWARD: case Primitive::CRAWL_BACKWARD: case Primitive::FLY:
        case Primitive::TAKEOFF: case Primitive::LAND: case Primitive::ROTATE: return true;
        }
        return false;
    }
    static bool valid_state(const ExecutionState& s) {
        const bool has = s.execution_id.has_value();
        if (s.edge_id.has_value() != has || s.edge_revision.has_value() != has || s.execution_status.has_value() != has) return false;
        if (!has) return true;
        switch (*s.execution_status) {
        case Execution::IN_PROGRESS: case Execution::SUCCEEDED: case Execution::FAILED:
        case Execution::STOPPED_EARLY: case Execution::CANCELLED: case Execution::DEFERRED: return true;
        }
        return false;
    }
    static bool same_state(const ExecutionState& a, const ExecutionState& b) {
        return a.graph_id == b.graph_id && a.graph_version == b.graph_version && a.state_sequence == b.state_sequence &&
            a.execution_id == b.execution_id && a.edge_id == b.edge_id && a.edge_revision == b.edge_revision &&
            a.execution_status == b.execution_status && a.confirmed_current_node_id == b.confirmed_current_node_id &&
            a.timestamp_ns == b.timestamp_ns;
    }
    bool validate(const WeightedGraph& g) {
        if (g.nodes.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) return false;
        index_.clear(); index_.reserve(g.nodes.size());
        for (std::size_t i = 0; i < g.nodes.size(); ++i) {
            M4_OP(node_validation);
            const auto& n = g.nodes[i];
            if (!valid_pose(n.pose) || !index_.emplace(n.id, static_cast<int>(i)).second) return false;
        }
        std::unordered_set<EdgeId> ids;
        for (const auto& n : g.nodes) for (const auto& e : n.outgoing) {
            M4_OP(edge_validation);
            if (!index_.count(e.to) || !ids.insert(e.id).second || !std::isfinite(e.weight) || e.weight < 0 ||
                !valid_primitive(e.primitive)) return false;
        }
        return true;
    }
    bool pending_valid() const {
        const auto& p = *pending_;
        auto it = index_.find(p.from);
        if (it == index_.end() || !index_.count(p.to)) return false;
        for (const auto& e : graph_->nodes[it->second].outgoing)
            if (e.id == p.edge) return e.to == p.to && e.edge_revision == p.edge_revision;
        return false;
    }
    void request_cancel() {
        cancel_requested_ = true; decision_ = {}; decision_.status = Status::CANCEL;
        decision_.cancellation = Cancellation{graph_id_, ticket_, {pending_->edge, pending_->edge_revision}};
    }
    void invalidate() { coverage_valid_ = false; graph_ = nullptr; route_.clear(); cursor_ = 0; candidates_ = 0; decision_ = {}; }
    bool reject() { invalidate(); if (pending_) request_cancel(); else decision_.status = Status::INVALID_INPUT; return false; }
    const Decision& stop(Status s) { decision_ = {}; decision_.status = s; return decision_; }
    const Edge& at(const Step& s) const { return graph_->nodes[s.from].outgoing[s.slot]; }
    bool is_failed(const Edge& e) const {
        const auto it = failed_.find(e.id);
        return (it != failed_.end() && it->second == e.edge_revision) ||
            (!deferred_.empty() && deferred_.count(e.id));
    }
    bool lower_id(int a, int b) const { return graph_->nodes[a].id < graph_->nodes[b].id; }

    // Nonrecursive Tarjan, only on nodes reachable from the confirmed anchor.
    // Components are emitted in reverse topological order. Count existing
    // unvisited candidates, then compute the largest attainable downstream count.
    // No reverse edges, geometry, or new movements are generated.
    void analyze_coverage(int source) {
        const auto n = graph_->nodes.size();
        std::unordered_map<Place,int,PlaceHash> owners;
        split_places_ = false;
        component_.assign(n, -1); remaining_.clear(); downstream_.clear(); score_.clear();
        std::vector<int> number(n, -1), low(n), best_exit(n), active;
        struct Frame { int u; std::size_t next; };
        std::vector<Frame> dfs;
        int seq = 0;
        auto push = [&](int v) { M4_OP(scc_vertices); number[v] = low[v] = seq++; active.push_back(v); dfs.push_back({v,0}); };
        push(source);
        while (!dfs.empty()) {
            auto& f = dfs.back(); const int u = f.u;
            const auto& row = graph_->nodes[u].outgoing;
            if (f.next < row.size()) {
                M4_OP(scc_edges); const auto& e = row[f.next++]; if (is_failed(e)) continue;
                const int v = index_.at(e.to);
                if (number[v] < 0) push(v);
                else if (component_[v] < 0) low[u] = std::min(low[u],number[v]);
                else best_exit[u] = std::max(best_exit[u],score_[component_[v]]);
                continue;
            }
            if (low[u] == number[u]) {
                const int c = static_cast<int>(remaining_.size());
                std::size_t begin = active.size()-1;
                while (active[begin] != u) --begin;
                int count = 0, best = 0;
                for (std::size_t j=begin;j<active.size();++j) {
                    const int v=active[j]; component_[v]=c;
                    best = std::max(best,best_exit[v]);
                    if (!target(v)) continue;
                    if (observation_mode_) { ++count; continue; }
                    auto entry = owners.emplace(place(graph_->nodes[v].pose),c);
                    if (!entry.second && entry.first->second==c) continue;
                    if (!entry.second) { split_places_=true; entry.first->second=c; }
                    ++count;
                }
                remaining_.push_back(count); downstream_.push_back(best); score_.push_back(count+best);
                active.resize(begin);
            }
            dfs.pop_back();
            if (!dfs.empty()) {
                const int p=dfs.back().u;
                low[p]=std::min(low[p],low[u]);
                // A finished child with an assigned component is a downstream
                // exit. An active child's exits are included with its component.
                if (component_[u] >= 0) best_exit[p] = std::max(best_exit[p],score_[component_[u]]);
            }
        }
        coverage_valid_=true;
    }
    bool preserves_coverage(int u,int v) const {
        const int a=component_[u], b=component_[v];
        // Finish reachable candidates in this returnable region before leaving.
        // If leaving is necessary, retain a maximum-candidate continuation.
        return a==b || (remaining_[a]==0 && score_[b]>0 && score_[b]==downstream_[a]);
    }
    // A direct reverse edge proves returnability without a graph-wide scan.
    // If every edge of the selected route is reversible, no reachable candidate
    // can be lost by following it. Otherwise analyze only once per valid view.
    bool known_reversible() {
        for (const auto& s : route_) {
            const NodeId from = graph_->nodes[s.from].id;
            bool reverse = false;
            for (const auto& e : graph_->nodes[s.to].outgoing) {
                M4_OP(reverse_edge_inspections);
                if (e.to == from && !is_failed(e)) { reverse = true; break; }
            }
            if (!reverse) return false;
        }
        return true;
    }
    bool select_route() {
        if (!choose_route()) return false;
        if (coverage_valid_ || (observation_mode_ ? targets_.size() : unoccupied_places_.size()) == 1 || known_reversible()) return true;
        analyze_coverage(index_.at(*current_));
        for (const auto& s : route_) if (!preserves_coverage(s.from,s.to)) return choose_route();
        return true;
    }
    // Hybrid 1.0 on eligible edges: direct minimum, otherwise bounded FIFO correction.
    bool choose_route() {
        M4_OP(route_choices);
        overflow_ = false;
        const int u = index_.at(*current_);
        const auto& row = graph_->nodes[u].outgoing;
        Weight min_w = std::numeric_limits<Weight>::infinity();
        Step local{u, -1, 0};
        for (std::size_t i = 0; i < row.size(); ++i) {
            M4_OP(direct_edge_inspections); const auto& e = row[i]; if (is_failed(e)) continue;
            const int v = index_.at(e.to);
            if (coverage_valid_ && !preserves_coverage(u,v)) continue;
            min_w = std::min(min_w, e.weight);
            if (target(v) && (local.to < 0 || e.weight < at(local).weight ||
                (e.weight == at(local).weight && lower_id(v, local.to)))) local = {u, v, i};
        }
        if (local.to >= 0 && at(local).weight == min_w) {
            M4_OP(route_extraction); route_.assign(1, local);
        } else {
            if (!std::isfinite(min_w)) return false;
            const Weight cap = local.to < 0 ? std::numeric_limits<Weight>::max() : at(local).weight;
            const int best = search(u, cap);
            if (best < 0) return false;
            route_.clear();
            for (int v = best; v != u;) {
                const auto& label = labels_[v];
                // Strict relaxation and nonnegative weights prevent predecessor cycles.
                if (route_.size() >= graph_->nodes.size() || label.parent < 0) {
                    route_.clear(); return false;
                }
                M4_OP(route_extraction); route_.push_back({label.parent, v, label.slot}); v = label.parent;
            }
            std::reverse(route_.begin(), route_.end());
        }
        cursor_ = 0;
        return true;
    }
    int search(int source, Weight cap) {
        M4_OP(search_calls);
        if (labels_.size() < graph_->nodes.size()) labels_.resize(graph_->nodes.size());
        if (epoch_ == std::numeric_limits<std::uint64_t>::max()) {
            for (auto& l : labels_) l.epoch = 0;
            epoch_ = 0;
        }
        ++epoch_;
        int head = source, tail = source, best = -1, pass_end = source;
        labels_[source] = {epoch_, 0.0, 0, -1, -1};
        while (head >= 0) {
            const int u = head; auto& here = labels_[u];
            head = here.next; if (head < 0) tail = -1; here.next = -1;
            const auto& row = graph_->nodes[u].outgoing;
            for (std::size_t i = 0; i < row.size(); ++i) {
                M4_OP(search_edge_inspections); const auto& e = row[i]; if (is_failed(e)) continue;
                const int v = index_.at(e.to);
                if (coverage_valid_ && !preserves_coverage(u,v)) continue;
                const auto sum = add(here.cost, e.weight);
                if (!sum) { overflow_ = true; continue; }
                const Weight cost = *sum; auto& label = labels_[v];
                if (cost > cap || (label.epoch == epoch_ && cost >= label.cost)) continue;
                if (label.epoch != epoch_) label.next = -1;
                M4_OP(relaxations); label.epoch = epoch_; label.cost = cost; label.parent = u; label.slot = i;
                if (target(v)) {
                    if (best < 0 || cost < labels_[best].cost ||
                        (cost == labels_[best].cost && lower_id(v, best))) best = v;
                } else if (label.next < 0 && tail != v) {
                    if (tail < 0) head = v; else labels_[tail].next = v;
                    tail = v;
                }
            }
            if (u == pass_end) {
                pass_end = tail;
                if (best >= 0) {
                    // Zero edges can tie the incumbent. Only strictly larger labels
                    // are safe to skip, including ties created by binary64 rounding.
                    int v = head;
                    while (v >= 0 && labels_[v].cost > labels_[best].cost) v = labels_[v].next;
                    if (v < 0) break;
                }
            }
        }
        return best;
    }
};
#undef M4_OP
} // namespace m4
