#include "../m4_global_planner.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
using namespace m4;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(__func__)+":"+std::to_string(__LINE__)+": " #x); } while(0)
Node node(NodeId id, Mobility m=Mobility::GROUND) { return {id,{double(id),0,0,0,m},{}}; }
Edge edge(EdgeId id,NodeId to,double w,Primitive p=Primitive::CRAWL_FORWARD,Revision r=1) { return {id,to,w,p,r,0}; }
WeightedGraph graph(std::initializer_list<NodeId> ids) {
    WeightedGraph g; g.schema_version="1";g.graph_id="mission-1";g.graph_version=1;g.coordinate_frame="fixed";
    g.state.graph_id=g.graph_id;g.state.graph_version=1;g.state.state_sequence=1;
    if(ids.size())g.state.confirmed_current_node_id=*ids.begin();
    for(auto id:ids)g.nodes.push_back(node(id));
    return g;
}
Command issue(Planner& p) { auto d=p.next();CHECK(d.status==Status::MOVE&&d.command);CHECK(!d.command->movements.empty());return *d.command; }
void report(WeightedGraph& g,const Command& c,std::optional<NodeId> v,Execution e=Execution::SUCCEEDED) {
    ++g.state.state_sequence;g.state.graph_version=g.graph_version;g.state.execution_id=c.execution_id;
    g.state.edge_id=c.movements.front().edge_id;g.state.edge_revision=c.movements.front().edge_revision;g.state.execution_status=e;g.state.confirmed_current_node_id=v;
}
void settle(Planner& p,WeightedGraph& g,const Command& c,std::optional<NodeId> v,Execution e=Execution::SUCCEEDED) {report(g,c,v,e);CHECK(p.install(g));}
const Edge& lookup(const WeightedGraph& g,NodeId from,EdgeRef ref) {
    for(const auto& n:g.nodes) if(n.id==from)for(const auto& e:n.outgoing)if(e.id==ref.edge_id&&e.edge_revision==ref.edge_revision)return e;
    throw std::runtime_error("edge missing");
}
void rotation() {
    auto g = graph({1, 2, 3});
    g.nodes[1].pose = g.nodes[0].pose;
    g.nodes[1].pose.yaw_rad = 1.0;
    g.nodes[0].outgoing = {edge(91, 2, 0, Primitive::ROTATE, 3)};
    g.nodes[1].outgoing = {edge(92, 3, 1)};
    Planner p;
    CHECK(p.install(g));
    auto turn = issue(p);
    CHECK(turn.movements.front().edge_id == 91 && turn.movements.front().edge_revision == 3);
    CHECK(!p.was_visited(2) && p.next().status == Status::WAIT_EXECUTION);
    settle(p, g, turn, 2);
    CHECK(p.was_visited(2) && *p.total_weight() == 0);
    CHECK(issue(p).movements.front().edge_id == 92);
}
void primitives_and_ids(){
    rotation();
    const NodeId hi=std::numeric_limits<NodeId>::max();Planner p;auto g=graph({hi,10,20,30,40,50});
    g.nodes[1].pose=g.nodes[0].pose;g.nodes[1].pose.yaw_rad=1.0; // heading-specific node
    g.nodes[0].outgoing={edge(hi,10,.5),edge(1,10,.9,Primitive::CRAWL_BACKWARD)};
    g.nodes[1].outgoing={edge(2,20,0,Primitive::CRAWL_BACKWARD)};g.nodes[2].outgoing={edge(3,30,2,Primitive::TAKEOFF)};
    g.nodes[3].pose.mobility_mode=Mobility::AIR;g.nodes[4].pose.mobility_mode=Mobility::AIR;
    g.nodes[3].outgoing={edge(4,40,3,Primitive::FLY)};g.nodes[4].outgoing={edge(5,50,1,Primitive::LAND)};
    CHECK(p.install(g));auto c=issue(p);CHECK(c.movements[0].edge_id==hi&&c.graph_id==g.graph_id);CHECK(p.next().status==Status::WAIT_EXECUTION);
    settle(p,g,c,10);CHECK(p.was_visited(hi)&&p.was_visited(10));
    for(NodeId v:{20,30,40,50}){c=issue(p);settle(p,g,c,v);}CHECK(p.next().status==Status::UNRESOLVED);CHECK(p.history().size()==5);CHECK(*p.total_weight()==6.5);
}
void zero_cycles(){Planner p;auto g=graph({10,20,30,40,50});g.nodes[0].outgoing={edge(1,20,0),edge(2,50,4)};g.nodes[1].outgoing={edge(3,10,0),edge(4,30,0)};g.nodes[2].outgoing={edge(5,20,0),edge(6,40,.25)};g.nodes[3].outgoing={edge(7,10,.25)};CHECK(p.install(g));for(NodeId v:{20,30,40}){auto c=issue(p);settle(p,g,c,v);}auto c=issue(p);CHECK(c.movements.size()==2&&c.movements[0].edge_id==7&&c.movements[1].edge_id==2);settle(p,g,c,10);c=issue(p);CHECK(c.movements.size()==1);settle(p,g,c,50);CHECK(p.next().status==Status::UNRESOLVED);}
void revisions(){Planner p;auto g=graph({10,20,30});g.nodes[0].outgoing={edge(1,20,1),edge(2,30,2)};g.nodes[1].outgoing={edge(3,30,2)};CHECK(p.install(g));auto c=issue(p);
    auto h=g;h.graph_version=2;h.nodes[1].outgoing[0].weight=.1;h.nodes[1].outgoing[0].edge_revision=2;std::swap(h.nodes[1],h.nodes[2]);CHECK(p.install(h));CHECK(p.next().status==Status::WAIT_EXECUTION);
    settle(p,h,c,20);CHECK(p.was_visited(20));c=issue(p);CHECK(c.movements[0].edge_id==3&&c.movements[0].edge_revision==2);settle(p,h,c,30);CHECK(p.next().status==Status::UNRESOLVED);CHECK(p.history().size()==2);
}
void cancellation_and_reanchor(){Planner p;auto g=graph({10,20,30});g.nodes[0].outgoing={edge(1,20,1),edge(2,30,2)};CHECK(p.install(g));auto c=issue(p);report(g,c,std::nullopt,Execution::IN_PROGRESS);CHECK(p.install(g));CHECK(p.next().status==Status::WAIT_EXECUTION);
    auto h=g;h.graph_version=2;h.nodes[0].outgoing.erase(h.nodes[0].outgoing.begin());CHECK(p.install(h));auto d=p.next();CHECK(d.status==Status::CANCEL&&d.cancellation->edge.edge_id==1&&d.cancellation->execution_id==c.execution_id);CHECK(p.next().status==Status::CANCEL);
    settle(p,h,c,std::nullopt,Execution::STOPPED_EARLY);CHECK(!p.was_visited(20)&&p.history().empty());CHECK(p.next().status==Status::WAIT_GRAPH);
    auto j=h;j.graph_version=3;j.nodes.push_back(node(99));j.nodes.back().outgoing={edge(9,30,.1)};j.state.confirmed_current_node_id=99;++j.state.state_sequence;j.state.graph_version=3;CHECK(p.install(j));CHECK(p.was_visited(99));c=issue(p);CHECK(c.movements[0].edge_id==9);settle(p,j,c,30);CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
}
void changed_edge_and_failure(){Planner p;auto g=graph({1,2,3});g.nodes[0].outgoing={edge(1,2,0),edge(2,3,1)};CHECK(p.install(g));auto c=issue(p);auto h=g;h.graph_version=2;h.nodes[0].outgoing[0].edge_revision=2;CHECK(p.install(h));CHECK(p.next().status==Status::CANCEL);settle(p,h,c,1,Execution::CANCELLED);c=issue(p);CHECK(c.movements[0].edge_id==1&&c.movements[0].edge_revision==2);settle(p,h,c,1,Execution::FAILED);c=issue(p);CHECK(c.movements[0].edge_id==2);settle(p,h,c,3);CHECK(!p.was_visited(2));}
void reset_fence(){Planner p;auto g=graph({10,20});g.nodes[0].outgoing={edge(1,20,1)};CHECK(p.install(g));auto c=issue(p);auto h=graph({30,40});h.graph_id=h.state.graph_id="mission-2";h.nodes[0].outgoing={edge(2,40,1)};CHECK(!p.install(h));CHECK(p.next().status==Status::CANCEL);report(g,c,10,Execution::CANCELLED);CHECK(!p.install(g));CHECK(p.next().status==Status::WAIT_GRAPH);CHECK(p.install(h));CHECK(!p.was_visited(10));CHECK(issue(p).movements[0].edge_id==2);}
void confirmation_integrity(){Planner p;auto g=graph({1,2});g.nodes[0].outgoing={edge(1,2,1)};CHECK(p.install(g));auto c=issue(p);auto h=g;report(h,c,2);h.state.edge_revision=99;CHECK(!p.install(h));CHECK(p.history().empty());CHECK(p.next().status==Status::CANCEL);report(g,c,2);CHECK(p.install(g));CHECK(p.history().size()==1&&p.was_visited(2));CHECK(p.install(g));CHECK(p.history().size()==1);CHECK(p.next().status==Status::UNRESOLVED);g.verified_complete_revision=g.graph_version;CHECK(p.install(g));CHECK(p.next().status==Status::COMPLETE);}
void validation_overflow(){for(double invalid:{-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){Planner p;auto g=graph({1,2});g.nodes[0].outgoing={edge(1,2,invalid)};CHECK(!p.install(g));CHECK(p.next().status==Status::INVALID_INPUT);} {Planner p;auto g=graph({1,2});g.state.confirmed_current_node_id.reset();CHECK(p.install(g));CHECK(p.next().status==Status::WAIT_GRAPH);} {Planner p;auto g=graph({1,2});g.nodes[0].outgoing={edge(1,2,0),edge(1,2,1)};CHECK(!p.install(g));} {Planner p;auto g=graph({1,2,3});double max=std::numeric_limits<double>::max();g.nodes[0].outgoing={edge(1,2,max)};g.nodes[1].outgoing={edge(2,1,max)};CHECK(p.install(g));auto c=issue(p);settle(p,g,c,2);auto h=g;h.graph_version=2;h.nodes[0].outgoing.push_back(edge(3,3,1));CHECK(p.install(h));CHECK(p.next().status==Status::COST_OVERFLOW);}}
void trap(){Planner p;auto g=graph({10,20,30});g.nodes[0].outgoing={edge(1,20,0),edge(2,30,.5)};g.nodes[2].outgoing={edge(3,20,.5)};CHECK(p.install(g));auto c=issue(p);CHECK(c.movements[0].edge_id==2);settle(p,g,c,30);c=issue(p);settle(p,g,c,20);CHECK(p.next().status==Status::UNRESOLVED);}
// Independent oracle: transitive closure, then component weights and DAG DP.
std::vector<int> attainable(const WeightedGraph& g,const Planner& p){
    int n=int(g.nodes.size());std::vector<std::vector<bool>> reach(n,std::vector<bool>(n));
    for(int i=0;i<n;++i){reach[i][i]=true;for(auto&e:g.nodes[i].outgoing)reach[i][e.to]=true;}
    for(int k=0;k<n;++k)for(int i=0;i<n;++i)if(reach[i][k])for(int j=0;j<n;++j)if(reach[k][j])reach[i][j]=true;
    std::vector<int> comp(n,-1),count;
    for(int i=0;i<n;++i)if(comp[i]<0){int c=int(count.size());count.push_back(0);for(int j=i;j<n;++j)if(reach[i][j]&&reach[j][i]){comp[j]=c;if(!p.was_visited(j))++count[c];}}
    std::vector<int> best=count;for(int pass=0;pass<n;++pass)for(int i=0;i<n;++i)for(auto&e:g.nodes[i].outgoing)if(comp[i]!=comp[e.to])best[comp[i]]=std::max(best[comp[i]],count[comp[i]]+best[comp[e.to]]);
    std::vector<int> out(n);for(int i=0;i<n;++i)out[i]=best[comp[i]];return out;
}
int brute(const WeightedGraph& g,int start,unsigned mask){
    const unsigned n=g.nodes.size();std::vector<bool> seen((1u<<n)*n);std::vector<std::pair<int,unsigned>> q{{start,mask}};seen[mask*n+start]=true;int best=0;
    for(std::size_t i=0;i<q.size();++i){auto [u,m]=q[i];best=std::max(best,__builtin_popcount(m));for(auto&e:g.nodes[u].outgoing){unsigned nm=m|(1u<<e.to);if(!seen[nm*n+e.to]){seen[nm*n+e.to]=true;q.push_back({int(e.to),nm});}}}return best;
}
void randomized(){std::mt19937_64 rng(61417);std::size_t decisions=0,exact=0;for(int trial=0;trial<2500;++trial){auto g=graph({});const int n=trial<500?4+int(rng()%7):4+int(rng()%17);g.state.confirmed_current_node_id=0;for(int i=0;i<n;++i)g.nodes.push_back(node(i));EdgeId id=1;for(int i=0;i<n;++i)for(int j=0;j<n;++j)if(i!=j&&rng()%5==0){g.nodes[i].outgoing.push_back(edge(id++,j,double(rng()%17)/4));if(rng()%4==0)g.nodes[i].outgoing.push_back(edge(id++,j,double(rng()%17)/4,Primitive::CRAWL_BACKWARD));}Planner p;CHECK(p.install(g));const int goal=attainable(g,p)[0]+1;if(trial<500){CHECK(goal==brute(g,0,1));++exact;}for(int iteration=0;iteration<n*n;++iteration){auto d=p.next();const NodeId source=*g.state.confirmed_current_node_id;auto max=attainable(g,p);const double inf=std::numeric_limits<double>::infinity();std::vector<double> dist(n,inf);dist[source]=0;for(int pass=0;pass<n;++pass)for(int u=0;u<n;++u)if(p.was_visited(u)&&std::isfinite(dist[u]))for(const auto& e:g.nodes[u].outgoing)dist[e.to]=std::min(dist[e.to],dist[u]+e.weight);double best=inf;for(int v=0;v<n;++v)if(!p.was_visited(v)&&max[v]==max[source])best=std::min(best,dist[v]);if(d.status==Status::UNRESOLVED||d.status==Status::NO_REACHABLE_TARGET){CHECK(max[source]==0);int count=0;for(int i=0;i<n;++i)if(p.was_visited(i))++count;CHECK(count==goal);break;}CHECK(d.status==Status::MOVE&&d.command);auto c=*d.command;NodeId u=source;double cost=0;std::unordered_set<NodeId> seen{u};for(auto r:c.movements){const auto& e=lookup(g,u,r);cost+=e.weight;u=e.to;CHECK(seen.insert(u).second);}CHECK(!p.was_visited(u));CHECK(max[u]==max[source]);CHECK(cost==best);++decisions;while(true){bool last=c.movements.size()==1;NodeId v=lookup(g,*g.state.confirmed_current_node_id,c.movements[0]).to;settle(p,g,c,v);if(last)break;c=issue(p);}CHECK(iteration+1<n*n);}}std::cout<<"randomized_graphs=2500, exact_state_space_cases="<<exact<<", fresh_decisions="<<decisions<<'\n';}
void complex_trap(){Planner p;auto g=graph({1,2,3,4});g.nodes[0].outgoing={edge(1,2,1),edge(2,3,2)};g.nodes[1].outgoing={edge(3,4,1)};g.nodes[2].outgoing={edge(4,1,2)};CHECK(p.install(g));for(NodeId v:{3,1,2,4}){auto c=issue(p);CHECK(lookup(g,*g.state.confirmed_current_node_id,c.movements.front()).to==v);settle(p,g,c,v);}CHECK(p.next().status==Status::UNRESOLVED);}
void lost_return(){Planner p;auto g=graph({1,2,3,4});g.nodes[0].outgoing={edge(1,2,1),edge(2,3,2)};g.nodes[1].outgoing={edge(3,1,1)};g.nodes[2].outgoing={edge(4,4,2)};CHECK(p.install(g));auto c=issue(p);CHECK(c.movements.front().edge_id==1);settle(p,g,c,2);auto h=g;h.graph_version=2;h.nodes[1].outgoing.clear();CHECK(p.install(h));CHECK(p.next().status==Status::NO_REACHABLE_TARGET);auto j=h;j.graph_version=3;j.nodes[1].outgoing={edge(5,1,1)};CHECK(p.install(j));c=issue(p);CHECK(c.movements.front().edge_id==5);}
void failure_rebuild(){Planner p;auto g=graph({1,2,3,4});g.nodes[0].outgoing={edge(1,2,1),edge(2,3,2)};g.nodes[1].outgoing={edge(3,1,1)};g.nodes[2].outgoing={edge(4,4,2)};CHECK(p.install(g));auto c=issue(p);CHECK(c.movements.front().edge_id==1);settle(p,g,c,1,Execution::FAILED);c=issue(p);CHECK(c.movements.front().edge_id==2);}
void no_unnecessary_return(){Planner p;auto g=graph({1,2,3});g.nodes[0].outgoing={edge(1,2,1)};g.nodes[1].outgoing={edge(2,1,1)};CHECK(p.install(g));auto c=issue(p);settle(p,g,c,2);CHECK(p.next().status==Status::NO_REACHABLE_TARGET);CHECK(p.history().size()==1);}
void large_sparse(){Planner p;auto g=graph({});g.state.confirmed_current_node_id=0;for(int i=0;i<100000;++i){auto n=node(NodeId(i)*100);if(i+1<100000)n.outgoing.push_back(edge(i+1,NodeId(i+1)*100,.25));g.nodes.push_back(std::move(n));}CHECK(p.install(g));for(int i=1;i<100000;++i){auto c=issue(p);settle(p,g,c,NodeId(i)*100);}CHECK(p.next().status==Status::UNRESOLVED&&p.history().size()==99999);}

// A heading is a state, not a separate physical destination. Keep it reachable
// and unvisited until acknowledged; use it if it opens a new route or view.
void heading_exploration(){
    {
        Planner p; auto g=graph({1,2,3});
        g.nodes[1].pose=g.nodes[0].pose;g.nodes[1].pose.yaw_rad=1;
        g.nodes[0].outgoing={edge(1,2,.01,Primitive::ROTATE),edge(2,3,1)};
        g.nodes[1].outgoing={edge(3,1,.01,Primitive::ROTATE)};
        g.nodes[2].outgoing={edge(4,1,1,Primitive::CRAWL_BACKWARD)};
        CHECK(p.install(g));auto c=issue(p);CHECK(c.movements.front().edge_id==2);
        settle(p,g,c,3);CHECK(!p.was_visited(2));
        // No useful target: no return trip to sweep heading aliases.
        CHECK(p.next().status==Status::UNRESOLVED);
    }
    {
        Planner p;auto g=graph({1,2,3,4});
        g.nodes[1].pose=g.nodes[0].pose;g.nodes[1].pose.yaw_rad=1;
        g.nodes[0].outgoing={edge(1,2,.1,Primitive::ROTATE),edge(2,4,4)};
        g.nodes[1].outgoing={edge(3,3,.2),edge(4,1,.1,Primitive::ROTATE)};
        g.nodes[2].outgoing={edge(5,1,1)};g.nodes[3].outgoing={edge(6,1,4)};
        CHECK(p.install(g));auto c=issue(p);
        CHECK(c.movements.size()==2&&c.movements[0].edge_id==1&&c.movements[1].edge_id==3);
        settle(p,g,c,1,Execution::FAILED);CHECK(!p.was_visited(2)&&p.history().empty());
        c=issue(p);CHECK(c.movements.front().edge_id==2);settle(p,g,c,4);
        CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    }
    {
        Planner p;auto g=graph({1,2,3});
        g.nodes[1].pose=g.nodes[0].pose;g.nodes[1].pose.yaw_rad=1;
        g.nodes[0].outgoing={edge(1,2,.01,Primitive::ROTATE),edge(2,3,1)};
        g.nodes[1].outgoing={edge(3,1,.01,Primitive::ROTATE)};
        g.nodes[2].outgoing={edge(4,1,1)};
        CHECK(p.install(g));auto c=issue(p);settle(p,g,c,3);
        g.verified_complete_revision=g.graph_version;CHECK(p.install(g));
        CHECK(p.next().status==Status::COMPLETE&&!p.was_visited(2));
        // Fresh graph, same XYZ heading aliases remain deferred; new position first.
        auto h=g;h.graph_version=2;h.verified_complete_revision.reset();
        h.nodes.push_back(node(4));h.nodes[2].outgoing.push_back(edge(5,4,2));
        h.nodes[3].outgoing={edge(6,3,2)};CHECK(p.install(h));c=issue(p);
        CHECK(c.movements.front().edge_id==5);
    }
    {
        Planner p;auto g=graph({1,2,3});
        g.nodes[1].pose=g.nodes[0].pose;g.nodes[1].pose.yaw_rad=1;
        g.nodes[0].outgoing={edge(1,2,.1,Primitive::ROTATE),edge(2,3,1)};
        g.nodes[1].outgoing={edge(3,1,.1,Primitive::ROTATE)};
        CHECK(p.install(g));auto c=issue(p);CHECK(c.movements.front().edge_id==2);
        settle(p,g,c,3);CHECK(p.next().status==Status::UNRESOLVED);
    }
}

// Mixed-heading random graphs: reversible cases have an independent shortest
// target oracle. In all cases check reachability at termination and spatial progress.
void randomized_headings(){
    std::mt19937_64 rng(433455ULL ^ 0x7cb41d291ULL);
    std::size_t choices=0, steps=0;
    for(int trial=0;trial<400;++trial){
        const int n=4+int(rng()%6), groups=2+int(rng()%3);
        const bool reversible=trial<200;
        auto g=graph({});g.state.confirmed_current_node_id=0;
        std::vector<int> loc(n);
        for(int i=0;i<n;++i){loc[i]=i<groups?i:int(rng()%groups);auto v=node(i);v.pose.x_m=loc[i];v.pose.yaw_rad=.1*i;g.nodes.push_back(v);}
        EdgeId id=1;
        for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){
            auto kind=loc[i]==loc[j]?Primitive::ROTATE:Primitive::CRAWL_FORWARD;
            if(reversible){if(j==i+1||rng()%3==0){g.nodes[i].outgoing.push_back(edge(id++,j,.25+double(rng()%20)/4,kind));g.nodes[j].outgoing.push_back(edge(id++,i,.25+double(rng()%20)/4,kind));}}
            else {if(rng()%3==0)g.nodes[i].outgoing.push_back(edge(id++,j,.25+double(rng()%20)/4,kind));if(rng()%3==0)g.nodes[j].outgoing.push_back(edge(id++,i,.25+double(rng()%20)/4,kind));}
        }
        Planner p;CHECK(p.install(g));unsigned mask=1;
        for(int round=0;round<n*n;++round){
            const int u0=int(*g.state.confirmed_current_node_id);auto d=p.next();
            std::vector<bool> occupied(groups,false);
            for(int i=0;i<n;++i)if(mask&(1u<<i))occupied[loc[i]]=true;
            const double inf=std::numeric_limits<double>::infinity();std::vector<double> dist(n,inf);dist[u0]=0;
            for(int pass=0;pass<n;++pass)for(int i=0;i<n;++i)for(auto& e:g.nodes[i].outgoing)dist[e.to]=std::min(dist[e.to],dist[i]+e.weight);
            double best=inf;for(int i=0;i<n;++i)if(!occupied[loc[i]])best=std::min(best,dist[i]);
            if(d.status!=Status::MOVE){
                CHECK(d.status==Status::UNRESOLVED||d.status==Status::NO_REACHABLE_TARGET);
                CHECK(best==inf);break;
            }
            auto c=*d.command;double actual=0.;int u=u0;
            for(auto ref:c.movements){CHECK(occupied[loc[u]]);auto& e=lookup(g,u,ref);actual+=e.weight;u=int(e.to);}
            CHECK(!occupied[loc[u]]);if(reversible)CHECK(actual==best);
            ++choices;
            while(true){bool last=c.movements.size()==1;int v=int(lookup(g,*g.state.confirmed_current_node_id,c.movements.front()).to);settle(p,g,c,v);mask|=1u<<v;++steps;if(last)break;c=issue(p);}
            CHECK(round+1<n*n);
        }
    }
    std::cout<<"randomized_heading_graphs=400, reversible=200, directed=200, choices="<<choices<<", confirmed_steps="<<steps<<'\n';
}
void observation_mode(){
    auto g=graph({1,2,3});Planner p;
    g.nodes[0].outgoing={edge(10,2,1),edge(11,3,2)};
    g.nodes[1].outgoing={edge(12,1,1)};
    CHECK(p.install(g));
    p.observation_targets({3});auto c=issue(p);
    CHECK(c.movements.front().edge_id==11);
    p.observation_targets({});
    CHECK(p.next().status==Status::CANCEL);
    settle(p,g,c,1,Execution::CANCELLED);
    CHECK(p.next().status==Status::UNRESOLVED);
    p.observation_targets({3});CHECK(issue(p).movements.front().edge_id==11);
}
void deferred_feedback() {
    auto g=graph({1,2});
    g.nodes[0].outgoing={edge(10,2,1),edge(11,2,2)};
    Planner p;
    CHECK(p.install(g));
    p.observation_targets({2});
    auto first=issue(p);
    CHECK(first.movements.front().edge_id==10);
    settle(p,g,first,1,Execution::DEFERRED);
    CHECK(p.has_deferred());
    auto alternative=issue(p);
    CHECK(alternative.movements.front().edge_id==11);
    settle(p,g,alternative,1,Execution::FAILED);
    CHECK(p.next().status==Status::NO_REACHABLE_TARGET);
    p.clear_deferred();
    CHECK(!p.has_deferred() && issue(p).movements.front().edge_id==10);
}

int main(){for(auto t:{std::pair{"deferred_feedback",deferred_feedback},std::pair{"observation_mode",observation_mode},std::pair{"heading_exploration",heading_exploration},std::pair{"randomized_headings",randomized_headings},std::pair{"primitives_ids",primitives_and_ids},std::pair{"zero_cycles",zero_cycles},std::pair{"revisions",revisions},std::pair{"cancellation_anchor",cancellation_and_reanchor},std::pair{"changed_edge_failure",changed_edge_and_failure},std::pair{"reset_fence",reset_fence},std::pair{"confirmation",confirmation_integrity},std::pair{"validation_overflow",validation_overflow},std::pair{"trap",trap},std::pair{"complex_trap",complex_trap},std::pair{"lost_return",lost_return},std::pair{"failure_rebuild",failure_rebuild},std::pair{"randomized",randomized},std::pair{"no_unnecessary_return",no_unnecessary_return},std::pair{"large_sparse",large_sparse}}){try{t.second();std::cout<<t.first<<",PASS\n";}catch(const std::exception&e){std::cerr<<t.first<<",FAIL,"<<e.what()<<'\n';return 1;}}}
