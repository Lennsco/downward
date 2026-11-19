#ifndef SEARCH_ALGORITHMS_PNGS_H
#define SEARCH_ALGORITHMS_PNGS_H

#include "../component.h"
#include "../search_algorithm.h"
#include <memory>
#include <string>
#include <vector>
#include <optional>

namespace pngs {

enum class MGraphSearch{
    BFS, ASTAR, BOTH
};



class PNG_Search : public SearchAlgorithm{
    protected:
    virtual void initialize() override;
    virtual SearchStatus step() override;
    virtual void save_plan_if_necessary() override;

    void build_neighborhood_graph();
    std::optional<Plan> extract_cheapest_plan(int seed_cost);
    void build_seed_graph(const Plan &seed_plan);
    int add_vertex(const State &state);
    void M_breadth_first_search(StateID seed_id, int current_run);
    void M_astar_search(StateID seed_id, int current_run);
    bool plan_validation(const Plan &plan);
    void reset_graph();
    int blind_h(const State &state) const;
    Plan read_plan_file(const std::string &path);

     struct Edge {  
        int target; //vertex index it points to
        OperatorID op; //which action to take / was taken
    };


    std::shared_ptr<SearchAlgorithm> seed_plan_search; //includes the option too first search for seed plan. 
    PerStateInformation<int> state_to_vertex;
    PerStateInformation<int> visited_in_run;
    PerStateInformation<int> g_in_run; // valid where visited_in_run[s] == current_run
    std::string plan_file;
    MGraphSearch m;
    int limit;
    int max_limit;
    int num_edges = 0;
    int min_operator_cost = 0; // task_properties::get_min_operator_cost(task_proxy)
    std::vector<StateID> verticies; //store just state id, which can lookup state.
    std::vector<std::vector<Edge>> link;  //needs a better name for this O -> O
    std::vector<char> vertex_is_goal; 
    int num_goal_verticies = 0; 
    Plan best_plan;
    int best_cost = 0;
    int current_limit = 0;
    bool seed_search_done = false;
    int next_run_id = 0; 
    int previous_num_vertices = 0;
    PerStateInformation<int> vertex_iteration;
    int current_iteration = 0;
    int iteration = 0; 




    SearchStatus best_status; //Returns the stauts of the search
    void update_best_status(
        const std::shared_ptr<SearchAlgorithm> &task_specific_search);

    public:
    PNG_Search(
        const std::shared_ptr<AbstractTask> &task,
        const std::shared_ptr<SearchAlgorithm>
            &search,
        std::string plan_file,
        MGraphSearch m,
        int limit,
        int max_limit,
        OperatorCost cost_type,
        int bound, double max_time, const std::string &description,
        utils::Verbosity verbosity);
        
    virtual void print_statistics() const override;
    virtual bool is_complete_within_bound() const override;
    };
 
}
#endif