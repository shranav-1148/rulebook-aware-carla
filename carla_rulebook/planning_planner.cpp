// Input: vertex_count edge_count, followed by source target clearance corridor.
// Vertex 0 is the start. The last vertex is the goal.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include "RulebookPlanner.h"

class DrivingScenario final : public ScenarioDiscrete<int> {
public:
    DrivingScenario(int vertices, int edges, bool safety)
        : ScenarioDiscrete<int>(0, vertices - 1), vertices(vertices),
          edges(edges), safety(safety) { setup(); }

private:
    int vertices, edges;
    bool safety;
    size_t clearance, corridor;

    void defineRulebook() override {
        clearance = rulebook.addRule(RuleSum("clearance deficit"));
        corridor = rulebook.addRule(RuleSum("squared corridor offset"));
        rulebook.setEquivalentClasses({{clearance}, {corridor}});
        if (safety) rulebook.addGTRelation(clearance, corridor);
        else rulebook.addGTRelation(corridor, clearance);
    }

    void buildGraph() override {
        for (int i = 0; i < vertices; ++i) addState(i);
        for (int i = 0; i < edges; ++i) {
            int from, to;
            double a, b;
            if (!(std::cin >> from >> to >> a >> b) || from < 0 ||
                to <= from || to >= vertices || !std::isfinite(a) ||
                !std::isfinite(b) || a < 0 || b < 0)
                throw std::runtime_error("Invalid forward motion edge");
            RulebookCost cost;
            cost.setRuleCost(clearance, a);
            cost.setRuleCost(corridor, b);
            graph.addEdge(state2vid.at(from), state2vid.at(to), cost, i);
        }
    }
public:
    int stateId(size_t vertex) const { return vid2state.at(vertex); }
};

int main(int argc, char** argv) {
    try {
        if (argc != 2 || (std::string(argv[1]) != "safety_first" &&
                          std::string(argv[1]) != "corridor_first"))
            throw std::runtime_error("Specify safety_first or corridor_first");
        int vertices, edges;
        if (!(std::cin >> vertices >> edges) || vertices < 2 || edges < 1)
            throw std::runtime_error("Invalid graph header");
        DrivingScenario scenario(vertices, edges, std::string(argv[1]) == "safety_first");
        RulebookPlanner<int> planner(scenario);
        auto path = planner.getOptimalPlan(scenario.getInit(), scenario.getGoal());
        if (path.empty()) throw std::runtime_error("No path to goal");
        std::cout << 0;
        for (const auto& edge : path)
            std::cout << ' ' << scenario.stateId(edge->to->vid);
        std::cout << '\n';
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
}
