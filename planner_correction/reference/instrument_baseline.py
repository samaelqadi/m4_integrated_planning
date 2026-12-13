from pathlib import Path
fields='install_calls node_validation edge_validation route_choices direct_edge_inspections target_checks search_calls search_edge_inspections relaxations scc_vertices scc_edges reverse_edge_inspections route_extraction route_refs place_lookups place_updates'.split()
p=Path('integration/m4_global_planner.hpp');s=p.read_text()
s=s.replace('namespace m4 {','''namespace m4 {
#ifdef M4_COUNT_OPS
struct OperationCounts { '''+'; '.join('std::uint64_t '+f+'=0' for f in fields)+'''; };
#define M4_OP(field) (++ops_.field)
#else
#define M4_OP(field) ((void)0)
#endif
''')
s=s.replace('    Planner() = default;', '''    Planner() = default;
#ifdef M4_COUNT_OPS
    const OperationCounts& counts() const { return ops_; }
    std::vector<std::size_t> live_sizes() const {
        return {index_.size(),known_.size(),0,0,history_.size(),route_.size(),labels_.size(),failed_.size(),
                component_.size(),remaining_.size(),downstream_.size(),score_.size()};
    }
#endif''')
s=s.replace('    bool install(const WeightedGraph& g) {','    bool install(const WeightedGraph& g) {\n        M4_OP(install_calls);')
s=s.replace('for (std::size_t i = 0; i < g.nodes.size(); ++i) {\n            const auto& n', 'for (std::size_t i = 0; i < g.nodes.size(); ++i) {\n            M4_OP(node_validation);\n            const auto& n')
s=s.replace('for (const auto& n : g.nodes) for (const auto& e : n.outgoing) {','for (const auto& n : g.nodes) for (const auto& e : n.outgoing) {\n            M4_OP(edge_validation);')
s=s.replace('const auto& e = at(route_[i]); cmd.movements.push_back', 'M4_OP(route_refs); const auto& e = at(route_[i]); cmd.movements.push_back')
s=s.replace('private:\n    struct Step', 'private:\n#ifdef M4_COUNT_OPS\n    OperationCounts ops_;\n#endif\n    struct Step')
s=s.replace('auto push = [&](int v) { number[v]', 'auto push = [&](int v) { M4_OP(scc_vertices); number[v]')
s=s.replace('const auto& e = row[f.next++]; if (is_failed(e)) continue;', 'M4_OP(scc_edges); const auto& e = row[f.next++]; if (is_failed(e)) continue;')
s=s.replace('for (const auto& e:graph_->nodes[active[j]].outgoing) {','for (const auto& e:graph_->nodes[active[j]].outgoing) {\n                        M4_OP(scc_edges);')
s=s.replace('bool known_reversible() const {','bool known_reversible() {').replace('for (const auto& e : graph_->nodes[s.to].outgoing)\n                if (e.to == from && !is_failed(e)) { reverse = true; break; }','for (const auto& e : graph_->nodes[s.to].outgoing) {\n                M4_OP(reverse_edge_inspections);\n                if (e.to == from && !is_failed(e)) { reverse = true; break; }\n            }')
s=s.replace('bool choose_route() {\n        overflow_', 'bool choose_route() {\n        M4_OP(route_choices);\n        overflow_')
s=s.replace('const auto& e = row[i]; if (is_failed(e)) continue;','M4_OP(direct_edge_inspections); const auto& e = row[i]; if (is_failed(e)) continue;',1)
s=s.replace('if (!visited_[v] && (local.to', 'M4_OP(target_checks); if (!visited_[v] && (local.to')
s=s.replace('route_.assign(1, local);','M4_OP(route_extraction); route_.assign(1, local);')
s=s.replace('route_.push_back({label.parent, v, label.slot});','M4_OP(route_extraction); route_.push_back({label.parent, v, label.slot});')
s=s.replace('int search(int source, Weight cap) {','int search(int source, Weight cap) {\n        M4_OP(search_calls);')
start=s.index('    int search(');s=s[:start]+s[start:].replace('const auto& e = row[i]; if (is_failed(e)) continue;', 'M4_OP(search_edge_inspections); const auto& e = row[i]; if (is_failed(e)) continue;').replace('label.epoch = epoch_; label.cost = cost;', 'M4_OP(relaxations); label.epoch = epoch_; label.cost = cost;').replace('if (!visited_[v]) {','M4_OP(target_checks); if (!visited_[v]) {')
s=s.replace('} // namespace m4','#undef M4_OP\n} // namespace m4');p.write_text(s)
p=Path('integration/native.cpp');s=p.read_text();s=s.replace('.def("remaining",[](Bridge& b){return b.planner.active_candidates();});','.def("remaining",[](Bridge& b){return b.planner.active_candidates();})\n#ifdef M4_COUNT_OPS\n        .def("metrics",[](Bridge& b){const auto& c=b.planner.counts();\n            return py::dict('+',\n                '.join('"'+f+'"_a=c.'+f for f in fields)+');})\n        .def("live_sizes",[](Bridge& b){return b.planner.live_sizes();})\n#endif\n        ;');p.write_text(s)
