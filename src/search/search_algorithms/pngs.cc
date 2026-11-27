#include "pngs.h"
#include "../plugins/plugin.h"
#include "../utils/component_errors.h"
#include "../utils/logging.h"
#include "../task_utils/task_properties.h"
#include "../per_state_information.h"
#include "../task_utils/successor_generator.h"
#include "../algorithms/priority_queues.h"
#include "../operator_cost.h"
#include "../utils/strings.h"
#include "../utils/system.h"
#include <deque>
#include <limits>
#include <algorithm>
#include <utility>
#include <iostream>
#include <unordered_map>
#include <fstream>
#include <cassert>


using namespace std;
namespace pngs{

PNG_Search::PNG_Search(
    const shared_ptr<AbstractTask> &task,
    const shared_ptr<SearchAlgorithm> &search,
    string plan_file,
    MGraphSearch m,
    int limit,
    int max_limit,
    OperatorCost cost_type, int bound,
    double max_time, const string &description, utils::Verbosity verbosity)
    : SearchAlgorithm( task, cost_type, bound, max_time, description, verbosity),
        seed_plan_search(search), //stores the plan found by the search in seed_plan_search
        state_to_vertex(-1),
        visited_in_run(-1), //Like lookup tables keyed by state. 
        plan_file(plan_file),
        m(m),
        limit(limit),
        max_limit(max_limit),
        best_status(SearchStatus::FAILED){
    
    min_operator_cost = task_properties::get_min_operator_cost(task_proxy);
    bool has_search = (seed_plan_search != nullptr);
    bool has_file = !plan_file.empty();
    utils::verify_argument(has_search || has_file, "Plan Neighborhood Graph Search needs either a search or an already established 'plan_file'.");
    utils::verify_argument(!(has_search && has_file), "Plan Neighborhood Graph Search accepts ONE argument:  search or an already established 'plan_file'.");
    
    }

void PNG_Search::initialize(){
    log << "Plan Neighboring Graph Search, bound = " << bound << endl;

    State initial_state = state_registry.get_initial_state();
    SearchNode node = search_space.get_node(initial_state);
    node.open_initial();

}

SearchStatus PNG_Search::step(){

    log << "The limit is set to: " << current_limit << endl; 

    if(!seed_search_done){
        seed_search_done = true;
        if(seed_plan_search){
        seed_plan_search ->search();
        update_best_status(seed_plan_search);
        seed_plan_search -> print_statistics();
    
        if(!seed_plan_search ->found_solution()){
            log << "No Plan found during Seed Search!!!" << endl;
            return get_finished_search_status();
        }
        best_plan = seed_plan_search ->get_plan();
        }else{
            best_plan = read_plan_file(plan_file);
        }

        if(!plan_validation(best_plan)){
            log << "seed plan not valid" << endl;
            return get_finished_search_status();
        }

        best_cost = calculate_plan_cost(best_plan, task_proxy);
        set_plan(best_plan);
        plan_manager.save_plan(best_plan, task_proxy, true); //saves sas1, initial plan
        log << "iteration 0: seed plan " << best_plan.size() << " action, cost " << best_cost << endl;

        current_limit = limit; //set Input Limit to current limit (for Anytime)
    
    }
        ++iteration;
        int expanded_before = statistics.get_expanded();
        int generated_before = statistics.get_generated();
        utils::Timer build_timer;

        reset_graph(); //reset the last graph, since there is a possible better route
        build_seed_graph(best_plan); //maybe change name to build_graph() or build_initial_graph(). Create current graph. 
        int num_seed_edges = num_edges;
        build_neighborhood_graph(); //Exploraation for current_limit. PNGS 

        utils::Duration build_time = build_timer.stop();
        int expanded_now = statistics.get_expanded() - expanded_before;
        int generated_now = statistics.get_generated( ) - generated_before;
        assert(num_edges <= num_seed_edges + generated_now);

        int cost_before = best_cost;
        utils::Timer extract_timer;

        Plan improved = extract_cheapest_plan(best_cost); //find cheapest plan. 
        utils::Duration extract_time = extract_timer.stop();

        bool accepted = !improved.empty() && plan_validation(improved);
        int new_cost = accepted ? calculate_plan_cost(improved, task_proxy) : best_cost;

        log << "PNGS iteration: " << iteration 
            << " L = " << current_limit
            << " V= " << verticies.size()
            << " E= " << num_edges
            << " goals= " << num_goal_verticies
            << " expanded= " << expanded_now
            << " build time = " << build_time
            << " extraction time = " << extract_time << endl;
            log  << "cost:  " << cost_before << " -> " << new_cost << endl;
        if(accepted){
            best_plan = move(improved);
            best_cost = new_cost;
            set_plan(best_plan);
            plan_manager.save_plan(best_plan, task_proxy, true);

        } //If the plan inproved, then adopt it and set new cost and save it. 

        if(verticies.size() == previous_num_vertices){
            log << "graph stopped growing..." << endl;
            return get_finished_search_status();
        } //If the graph size remains the same, then it probably found the whole reachable area. Thus more limit does not change a thing. 

        previous_num_vertices = verticies.size();
        

    if(current_limit >= max_limit){ //Stops the doubling of current_limit
        log << "MAX Limit reached..." << endl;
        return get_finished_search_status();
    }

    current_limit = min(current_limit *2, max_limit); //Anytime, if current exeeds max than set current to max. 
    return IN_PROGRESS;

   
}

void PNG_Search::reset_graph(){ //Resets graph for each round for search of the best plan. 
    verticies.clear();
    edges.clear();
    edge_start.clear();
    edge_count.clear();
    vertex_is_goal.clear();
    num_edges = 0;
    num_goal_verticies = 0;
    ++current_iteration; //Date stamp for the new round. For State keyed tables.
}

void PNG_Search::print_statistics() const{
    statistics.print_detailed_statistics();
    search_space.print_statistics();
}

Plan  PNG_Search::read_plan_file(const string &plan_path){ //Read actions ->Translate OperatorID, by stripping the plan to its op_names and matching it to their IDs.
    ifstream infile(plan_path);
    if(!infile){ //there exists no file
        cerr << "Error while finding / opening the plan." << endl; 
        utils::exit_with(utils::ExitCode::SEARCH_INPUT_ERROR);
    }

    OperatorsProxy operators = task_proxy.get_operators();
    unordered_map<string, int> name_to_index;
    for(OperatorProxy op : operators){
        name_to_index[op.get_name()] = op.get_id(); //gib am op_namen die entsprechende ID
        
    }
    assert(name_to_index.size() == operators.size()); //Every Op should be one line, for lookup

    Plan plan; 
    string line;
    int line_num = 0; 
    while(getline(infile, line)){ //read until line break, return stream
        ++line_num; //for error handling 
        utils::strip(line);

        if(line.empty() || line[0] == ';'){ //; is a comment 
            continue; 
        }
        if (line.front() != '(' || line.back() != ')'){
            cerr << plan_path << ':' << line_num << ": FAIL, expected (action name), got :  " << line << endl; 
            utils::exit_with(utils::ExitCode::SEARCH_INPUT_ERROR);
        }
        string name = line.substr(1, line.size() - 2);// strip from ( and ), ind 1 and ind 3 if size 5.
        utils::strip(name); //To make sure not that (. pick ball1 .) . is a leerzeichen.

        auto it = name_to_index.find(name); //points to the found entry, iterator
        if(it == name_to_index.end()){ // if it = end nothing found. 
            cerr << plan_path << ":" << line_num << ": task has no operator named: " << name << endl;
            utils::exit_with(utils::ExitCode::SEARCH_INPUT_ERROR);
        }
        plan.push_back(OperatorID(it -> second)); //second is the id. build the OperatorID form the id (int). 
    }
    log << "Read " << plan.size() << " actions from " << plan_path << endl;
    return plan;
}

bool PNG_Search::is_complete_within_bound() const{
    //log << "complete within bound works" << endl;
    return best_status == SearchStatus::UNSOLVABLE_WITHIN_BOUND ||
           best_status == SearchStatus::UNSOLVABLE ||
           best_status == SearchStatus::SOLVED;
    
}

void PNG_Search::update_best_status( //from iterated_search.cc
    const shared_ptr<SearchAlgorithm> &task_specific_search) {
    if (best_status == SearchStatus::SOLVED ||
        best_status == SearchStatus::UNSOLVABLE) {
        return;
    }
    SearchStatus current_search_status =
        task_specific_search->get_status();

    switch (current_search_status) {
    case SearchStatus::SOLVED:
    case SearchStatus::UNSOLVABLE:
        best_status = current_search_status;
        break;
    case SearchStatus::UNSOLVABLE_WITHIN_BOUND:
        /*
           We ignore inner bounds if the inner search did not check up to the
           outer bound.
        */
        if (task_specific_search->get_bound() >= bound) {
            best_status = current_search_status;
        }
        break;
    case SearchStatus::FAILED:
    case SearchStatus::TIMEOUT:
    case SearchStatus::IN_PROGRESS:
        break;
    }
} 

int PNG_Search::add_vertex(const State &state){ //verticies are created or tell where it is. 
    
    if(vertex_iteration[state] == current_iteration){ //Is this state stamped with the current round?
        return state_to_vertex[state]; //yes return the recorded position. If the stamp is from the current round then its already explored. 
    }

    int index = verticies.size(); //If no then build new entry. Give it a new free pos. 
    verticies.push_back(state.get_id());
    edge_start.push_back(0);
    edge_count.push_back(0);
    state_to_vertex[state] = index;
    bool cond = task_properties::is_goal_state(task_proxy, state);
    vertex_iteration[state] = current_iteration;

    if(cond){
        num_goal_verticies++; 
    }
    vertex_is_goal.push_back(cond); //Bool gets converted into char and sets 1 or 0. 

    return index; 


}

void PNG_Search::build_seed_graph(const Plan &seed_plan){ //Builds the graph from the initial state to goal. 

    
    State current = state_registry.get_initial_state();
    int from = add_vertex(current);
    
    for(OperatorID op_id : seed_plan){ 
        OperatorProxy op = task_proxy.get_operators()[op_id];

        if(!task_properties::is_applicable(op,current)){
            log << "has no applicable operations to current node: " << op.get_name() << "+ " << op_id << endl;
            break; 
        }

        State next = state_registry.get_successor_state(current,op);
        int target = add_vertex(next);
        edge_start[from] = static_cast<int>(edges.size());
        edge_count[from] = 1; 
        edges.push_back(Edge{target, op_id});
        ++num_edges;
        current = next;
        from = target;  

    }
    
    bool cond = task_properties::is_goal_state(task_proxy, current);
    log << "Number of vertices: " << verticies.size() << " \nNumber of Edges: " << num_edges << " \n final state is goal state? " << boolalpha << cond << endl;
    
}

int PNG_Search::blind_h(const State &state) const {
    if (task_properties::is_goal_state(task_proxy, state))
        return 0;
    else
        return min_operator_cost;
}

void PNG_Search::M_breadth_first_search(StateID seed_id, int current_run){ //bfs for exploration. BFS with budget = M

    deque<StateID> queue;
    queue.push_back(seed_id);
    visited_in_run[state_registry.lookup_state(seed_id)] = current_run; 
    int num_expanded_in_run = 0; //how many new states have been found

    while(!queue.empty() && num_expanded_in_run < current_limit){ //explore with current limit. 
        StateID id = queue.front(); 
        queue.pop_front();
        State state = state_registry.lookup_state(id);
        int from = state_to_vertex[state];
        statistics.inc_expanded();
        ++num_expanded_in_run; 


        vector<OperatorID> ops; //what actions can I take from vertex "from"
        successor_generator.generate_applicable_ops(state, ops);

        bool write_edges = (edges_written_in_iteration[state]!= current_iteration);
        edges_written_in_iteration[state] = current_iteration;

        if(write_edges){
            edge_start[from] = static_cast<int>(edges.size());
            edge_count[from] = 0;
        }

        for(OperatorID op_id : ops){
            OperatorProxy op = task_proxy.get_operators()[op_id];
            State next = state_registry.get_successor_state(state, op);
            statistics.inc_generated();
            
            int target = add_vertex(next);
            if(write_edges){
                edges.push_back(Edge{target, op_id});
                ++edge_count[from];
                ++num_edges; //If new neighbor found add it. 
            }

            bool new_for_this_run = (visited_in_run[next]) != current_run; //Has this exploration already queued in this place? 
            if(new_for_this_run){
                visited_in_run[next] = current_run;
                queue.push_back(next.get_id());
            }

        }

    }

}

void PNG_Search::M_astar_search(StateID seed_id, int current_run){ //blind A* for exploration. BFS with budget = M

    priority_queues::AdaptiveQueue<int> queue;
    State seed = state_registry.lookup_state(seed_id);
    visited_in_run[seed] = current_run;
    g_in_run[seed] = 0;
    queue.push(blind_h(seed), state_to_vertex[seed]);
    int num_expanded_in_run = 0;

    while(!queue.empty() && num_expanded_in_run < current_limit){
        pair<int, int> top = queue.pop();
        int key = top.first;
        int from = top.second;

        State state = state_registry.lookup_state(verticies[from]);
        
        if(g_in_run[state] + blind_h(state) < key){
            continue;
        }

        statistics.inc_expanded();
        ++num_expanded_in_run;

        vector<OperatorID> ops; //what actions can I take from vertex "from"
        successor_generator.generate_applicable_ops(state, ops);
        
        bool write_edges = (edges_written_in_iteration[state]!= current_iteration);
        edges_written_in_iteration[state] = current_iteration;

        if(write_edges){
            edge_start[from] = static_cast<int>(edges.size());
            edge_count[from] = 0;
        }

        for(OperatorID op_id : ops){
            OperatorProxy op = task_proxy.get_operators()[op_id];
            State next = state_registry.get_successor_state(state, op);
            statistics.inc_generated();
            int target = add_vertex(next);
            if(write_edges){
                edges.push_back(Edge{target, op_id});
                ++edge_count[from];
                ++num_edges;
            }

            int step = get_adjusted_action_cost(op, PLUSONE, is_unit_cost);
            int new_g = g_in_run[state] + step;
            bool unseen = visited_in_run[next] != current_run;

            if(unseen || new_g < g_in_run[next]){
                visited_in_run[next] = current_run;
                g_in_run[next] = new_g;
                queue.push(new_g + blind_h(next), target);
            }

        }

    }  
   

}

void PNG_Search::build_neighborhood_graph(){

    int num_seed_vertices = verticies.size(); 
    for (int i = 0; i < num_seed_vertices; i++){
        if(m == MGraphSearch::BFS || m == MGraphSearch::BOTH){
             M_breadth_first_search(verticies[i], next_run_id++);
        }

        if(m == MGraphSearch::ASTAR || m == MGraphSearch::BOTH){
             M_astar_search(verticies[i], next_run_id++);
        }
    }
    log << "|V|: " << verticies.size() << "\n Edges: " << num_edges << "\n seeds: " << num_seed_vertices << " \n limit: " << current_limit << endl;


} //TODO: Algortihm like in thesis 2. PNGS. 

bool PNG_Search::plan_validation(const Plan &plan){ //Takes plan and checks for each step if action is applicable from start to finish.
     State current = state_registry.get_initial_state();
 
     for(OperatorID op_id : plan){ 
        OperatorProxy op = task_proxy.get_operators()[op_id];

        if(!task_properties::is_applicable(op,current)){
            log << "INVALID:  " << op.get_name() << " not applicable at step k:  " << op_id << endl;
            return false;
        }

        current = state_registry.get_successor_state(current,op);  

    }
    if(!task_properties::is_goal_state(task_proxy, current)){
            log << "INVALID: final state is not a goal state" << endl;
            return false; 
       }

    log << "Plan validated: " << plan.size() << " actions, reaches goal" << endl;
    return true;

}


//If there are invalid plans we return an empty plan called null_plan. 
//An empty_plan can be valid if start == goal, but we aswell check for NO IMPROVEMENT, the seed_cost would be 0. 
Plan PNG_Search::extract_cheapest_plan(int seed_cost){   //Find shortcut, dijkstra. 
    if(num_goal_verticies == 0){
       log << "Neigborhooxd graph contains no goal vertex." << endl;
       Plan null_plan;
         return null_plan;
    } //If no goal why even using dijstra

    priority_queues::AdaptiveQueue<int> open_queue;
    int n = verticies.size();
    const int INF = numeric_limits<int>::max(); //int limit
    vector<int> distance(n, INF);
    vector<int> parent_vertex(n,-1);
    vector<OperatorID> parent_op(n,OperatorID::no_operator);
 
    distance[0] = 0; //set initial state to 0.
    open_queue.push(0,0); //push initial state + cost to 0
    int goal_vertex  = -1; 

    while(!open_queue.empty()){
        pair<int,int> top = open_queue.pop(); //<cost, place>
        int key = top.first; //cost it was pushed with
        int vert = top.second; //vertex it was pushed with, its appointed to. 
        if(distance[vert] < key ){ //is the cheapest cost to reach place vert that i know less then the cost? Compares the cost stored in item against the current cost known.
            continue;   //If found there is a cheaper way to get to vert.
        }
        if(vertex_is_goal[vert] == 1){ //if vert is gaol (1=true) then store it as goal. Stop since you found goal. 
            goal_vertex = vert;
            break;
        }

        int begin = edge_start[vert];
        int end = begin + edge_count[vert];

        for(int i = begin; i < end; i++){ //loops over every outgoing edge of vert. 
            const Edge &edge = edges[i];
            int edge_cost = task_proxy.get_operators()[edge.op].get_cost();
            int new_cost = distance[vert] + edge_cost;
            if(new_cost < distance[edge.target]){ //found a cheaper route
                distance[edge.target] = new_cost;
                parent_vertex[edge.target] = vert;
                parent_op[edge.target] = edge.op; 
                open_queue.push(new_cost, edge.target);

            }
        }

    }
     if(goal_vertex == -1){
         log << "Goal vertex is not reachable in the neighorhood graph" << endl;
         Plan null_plan;
         return null_plan;
 
    }

    Plan plan_extracted; 
    int v = goal_vertex; //walks backwards through the graph. 
    while(v != 0){ //0 = initial state
        plan_extracted.push_back(parent_op[v]);
        v = parent_vertex[v];
        
    }
    reverse(plan_extracted.begin(), plan_extracted.end());

 
    int extracted_cost = distance[goal_vertex];
    log << "Plan EXTRACTED: " << plan_extracted.size() << " ACTIONS, COST " << distance[goal_vertex] << endl;
  
    if(extracted_cost == seed_cost){
         log << "No improvement" << endl;
         Plan null_plan;
         return null_plan;
    }

    if(extracted_cost > seed_cost){
        log << "Impossible" << endl;
        Plan null_plan;
        return null_plan;
    }

   
    log << "Improvement " << seed_cost << " to:" << extracted_cost <<  endl;
    return plan_extracted;

}

void PNG_Search::save_plan_if_necessary(){
    //Like in iterated_search.cc 

    if(!found_solution()){
        return;
    }

    log << "Plan lenght: " << best_plan.size() << " steps" << endl;
    log << "plan cost: " << best_cost << endl;

}

class PNGSearchFeature : public plugins::TypedFeature<TaskIndependentSearchAlgorithm> {
    public:
    PNGSearchFeature() : TypedFeature("pngs"){
        document_title("Plan Neighborhood Graph Search");
        document_synopsis("PNGS Skeleton");

        add_option<shared_ptr<TaskIndependentSearchAlgorithm>>(
            "search", "search algorithm that returns an initial seed plan", plugins::ArgumentInfo::NO_DEFAULT);
        
        add_option<string>(
            "plan_file", "Already found initial seed plan", plugins::ArgumentInfo::NO_DEFAULT);

        add_option<MGraphSearch>(
            "m", "graph search method m, like {bfs, astar, both}", "bfs");

        add_option<int>(
            "limit", "limit denotes the exploration Limit of the search",plugins::ArgumentInfo::NO_DEFAULT, plugins::Bounds("1", "infinity"));

        add_option<int>(
            "max_limit", "max_limit denotes when limit should stop", "100000", plugins::Bounds("0", "infinity"));

        add_search_algorithm_options_to_feature(*this, "pngs");

    }

    virtual shared_ptr<TaskIndependentSearchAlgorithm> create_component(
        const plugins::Options &opts) const override{
            return components::make_auto_task_independent_component<PNG_Search, SearchAlgorithm>(
                opts.get<shared_ptr<TaskIndependentSearchAlgorithm>>(
                "search", nullptr),
                opts.get<string>("plan_file", ""),
                opts.get<MGraphSearch>("m"),
                opts.get<int>("limit"),
                opts.get<int>("max_limit"),
                get_search_algorithm_arguments_from_options(opts));
    }
    //TODO: For the first part I want to test for one search algo and then to improve it.
    //TODO: If above works. Reconstruct for a search_list add_list_option, to use multiple searches for pngs. 
};

static plugins::FeaturePlugin<PNGSearchFeature> _plugin; //This should put PNGS into a global regestry 

static plugins::TypedEnumPlugin<MGraphSearch> _enum_plugin( //Aus enforced_hill_climbing_search.cc:296
    {{"bfs",
      "Set Graph Search Method M to bfs."},
     {"astar",
      "Set Graph Search Method M to A* ."},
      {"both",
      "Set Graph Search Method M to bfs + A* ."},
      });
}    
