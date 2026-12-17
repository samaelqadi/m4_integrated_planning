#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "m4_global_planner.hpp"
namespace py = pybind11;
using namespace m4;
using namespace pybind11::literals;

struct Bridge {
    WeightedGraph g;
    Planner planner;
    Bridge(std::string id, std::string frame) {
        g.graph_id = g.state.graph_id = id;
        g.coordinate_frame = frame;
        g.schema_version = "1.0";
    }
    void load(Revision version, int64_t stamp, py::object states, py::iterable arcs) {
        std::unordered_map<NodeId,size_t> rows;
        std::vector<Node> nodes;
        nodes.reserve(py::len(states));
        for (auto item : states.attr("items")()) {
            auto [id,pose] = item.cast<std::pair<NodeId,py::tuple>>();
            auto [x,y,z,yaw,mode] = pose.cast<std::tuple<double,double,double,double,std::string>>();
            if (mode!="WALK" && mode!="FLY") throw py::value_error("unknown mode");
            rows.emplace(id,nodes.size());
            nodes.push_back({id,{x,y,z,yaw,mode=="WALK"?Mobility::GROUND:Mobility::AIR},{}});
        }
        for (auto item : arcs) {
            auto [id,src,dst,w,m,r] = item.cast<std::tuple<EdgeId,NodeId,NodeId,double,int,Revision>>();
            nodes.at(rows.at(src)).outgoing.push_back({id,dst,w,static_cast<Primitive>(m),r,stamp});
        }
        g.nodes.swap(nodes);
        g.graph_version=version;
        g.timestamp_ns=stamp;
        g.verified_complete_revision.reset();
        if (!planner.install(g)) throw py::value_error("invalid publication");
    }
    bool feedback(Revision v, uint64_t seq, int64_t stamp, std::optional<NodeId> anchor,
                  std::optional<uint64_t> ticket, std::optional<EdgeId> edge,
                  std::optional<Revision> rev, std::optional<int> status) {
        ExecutionState st{g.graph_id,v,seq,ticket,edge,rev,std::nullopt,anchor,stamp};
        if(status) st.execution_status=static_cast<Execution>(*status);
        auto before=g.state;
        g.state=st;
        if(planner.install(g)) return true;
        g.state=before;
        return false;
    }
    py::dict next(bool budget) {
        const auto& d=planner.next(budget);
        static constexpr const char* names[]={"MOVE","WAIT_EXECUTION","CANCEL","WAIT_GRAPH",
            "NO_REACHABLE_TARGET","UNRESOLVED","COMPLETE","INVALID_INPUT","COST_OVERFLOW","BUDGET"};
        py::dict out("status"_a=names[static_cast<int>(d.status)]);
        auto ref=[](EdgeRef e){return py::dict("edge_id"_a=e.edge_id,"edge_revision"_a=e.edge_revision);};
        if(d.command) {
            const auto& c=*d.command;
            py::list moves;
            for(auto e:c.movements) moves.append(ref(e));
            out["command"]=py::dict("graph_id"_a=c.graph_id,"execution_id"_a=c.execution_id,"movements"_a=moves);
        }
        if(d.cancellation) {
            const auto& c=*d.cancellation;
            out["cancellation"]=py::dict("graph_id"_a=c.graph_id,"execution_id"_a=c.execution_id,"edge"_a=ref(c.edge));
        }
        return out;
    }
};
PYBIND11_MODULE(_native,m){
    py::class_<Bridge>(m,"Bridge")
        .def(py::init<std::string,std::string>())
        .def("load",&Bridge::load).def("feedback",&Bridge::feedback).def("next",&Bridge::next,py::arg("budget")=false)
        .def("targets",[](Bridge& b,std::unordered_set<NodeId> ids){
            b.g.verified_complete_revision.reset();
            b.planner.observation_targets(std::move(ids));
        })
        .def("clear_deferred",[](Bridge& b){b.planner.clear_deferred();})
        .def("has_deferred",[](Bridge& b){return b.planner.has_deferred();})
        .def("suspend",[](Bridge& b){WeightedGraph invalid; b.planner.install(invalid);})
        .def("complete",[](Bridge& b,Revision v){b.g.verified_complete_revision=v;})
        .def("clear_complete",[](Bridge& b){b.g.verified_complete_revision.reset();})
        .def("total",[](Bridge& b){return b.planner.total_weight();})
        .def("remaining",[](Bridge& b){return b.planner.active_candidates();})
#ifdef M4_COUNT_OPS
        .def("metrics",[](Bridge& b){const auto& c=b.planner.counts();
            return py::dict("install_calls"_a=c.install_calls,
                "node_validation"_a=c.node_validation,
                "edge_validation"_a=c.edge_validation,
                "route_choices"_a=c.route_choices,
                "direct_edge_inspections"_a=c.direct_edge_inspections,
                "target_checks"_a=c.target_checks,
                "search_calls"_a=c.search_calls,
                "search_edge_inspections"_a=c.search_edge_inspections,
                "relaxations"_a=c.relaxations,
                "scc_vertices"_a=c.scc_vertices,
                "scc_edges"_a=c.scc_edges,
                "reverse_edge_inspections"_a=c.reverse_edge_inspections,
                "route_extraction"_a=c.route_extraction,
                "route_refs"_a=c.route_refs,
                "place_lookups"_a=c.place_lookups,
                "place_updates"_a=c.place_updates);})
        .def("live_sizes",[](Bridge& b){return b.planner.live_sizes();})
#endif
        ;
}
