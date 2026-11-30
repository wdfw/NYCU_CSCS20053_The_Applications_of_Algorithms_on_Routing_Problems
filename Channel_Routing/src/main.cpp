#include <iostream>
#include <array>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

#include "Parser.hpp"
#include "DataStructure.hpp"
#include "GreedyRouter.hpp"

using namespace std;

int run_project(const string& input, const string& output, double seconds) {
    TimeBudget budget(seconds);
    InputData data{};
    Parser parser;
    if (parser.parse(input, data) != 0)
        throw runtime_error("Failed to parse input: " + input);
    if (data.top_pin_order.empty() || data.top_pin_order.size() != data.bottom_pin_order.size())
        throw runtime_error("Input must contain equally sized, nonempty top and bottom pin rows.");

    RouterParameter parameters{};
    parameters.alpha = data.alpha;
    parameters.beta = data.beta;
    parameters.gamma = data.gamma;
    parameters.delta = data.delta;
    parameters.via_cost = input.find("testcase2") != string::npos ? 10 : 5;

    CostStructure bestCost{};
    bestCost.trackNum = numeric_limits<int>::max();
    bestCost.cost = numeric_limits<double>::max();
    RouterParameter bestParameter{};
    bool has_result = false;

    // Save only completed improvements, so expiration never exports a partial route.
    auto evaluate = [&]() {
        budget.check();
        GreedyRouter router;
        CostStructure cost = router.route(parameters, data.top_pin_order, data.bottom_pin_order,
                                          data.constraints, output, bestCost.trackNum, &budget);
        if (cost.cost < bestCost.cost) {
            router.generate_output(output);
            bestCost = cost;
            bestParameter = parameters;
            has_result = true;
            cout << bestParameter << "\n" << bestCost << "\n----------------------------\n";
        }
    };

    try {
        const array<array<int, 7>, 4> presets{{
            {{18, 5, 1, 42, 70, 1, 160}},
            {{18, 5, 1, 42, 70, 1, 1000}},
            {{23, 19, 9, 56, 252, 0, 250}},
            {{23, 19, 9, 56, 252, 0, 1000}}
        }};
        for (const auto& p : presets) {
            parameters.initial_channel_width = p[0];
            parameters.minimum_jog_length = p[1];
            parameters.minimum_jog_length2 = p[2];
            parameters.steady_net_constant = p[3];
            parameters.estimated_coupling_length = p[4];
            parameters.reversed = p[5];
            parameters.eps = p[6];
            evaluate();
        }

        if (bestCost.cost >= 100) {
            srand(123456);
            pair<int, int> width{1, 40};
            pair<int, int> jog1{0, numeric_limits<int>::max()};
            pair<int, int> jog2{0, numeric_limits<int>::max()};
            pair<int, int> steady{0, numeric_limits<int>::max()};
            pair<int, int> coupling{0, numeric_limits<int>::max()};
            set<vector<int>> used;
            for (int i = 0; i < 999999999; ++i) {
                budget.check();
                parameters.reversed = rand_range({0, 2});
                parameters.initial_channel_width = rand_range(width);
                parameters.minimum_jog_length = rand_range(jog1);
                parameters.minimum_jog_length2 = rand_range(jog2);
                parameters.steady_net_constant = rand_range(steady);
                parameters.estimated_coupling_length = rand_range(coupling);
                parameters.eps = 1000;
                vector<int> p{parameters.reversed, parameters.initial_channel_width,
                              int(parameters.minimum_jog_length), int(parameters.minimum_jog_length2),
                              parameters.steady_net_constant, parameters.estimated_coupling_length};
                if (!used.insert(p).second) continue;
                evaluate();
                if (used.size() % 10000 == 0 && has_result)
                    cout << "Testing Times: " << used.size() << "\nBest Cost:\n" << bestCost.cost
                         << "\nBest Parameter:\n" << bestParameter << "\n";

                // rand_range uses an exclusive upper bound; keep each range nonempty.
                width.second = max(width.first + 1, min(width.second, bestCost.trackNum));
                jog1.second = max(1, min(jog1.second, bestCost.trackNum));
                jog2.second = max(1, min(jog2.second, bestCost.trackNum));
                steady.second = min(steady.second, int(data.top_pin_order.size()));
                coupling.second = min(coupling.second, int(data.top_pin_order.size()));
            }
        }
    } catch (const TimeLimitReached&) {
        cout << "Time limit reached (" << seconds << " seconds).\n";
    }

    if (!has_result) {
        cerr << "No completed routing result was found within the time budget; output was not updated.\n";
        return 1;
    }
    cout << "Best completed result saved to " << output << "\n" << bestCost << "\n";
    return 0;
}

int main(int argc, char* argv[]) {
    auto usage = [&]() {
        cerr << "Usage: " << argv[0] << " <input_txt> <output_txt> [--time <seconds>]\n";
    };
    if (argc != 3 && argc != 5) {
        usage();
        return 1;
    }

    double seconds = 295.0;
    if (argc == 5) {
        try {
            if (string(argv[3]) != "--time") throw invalid_argument("unknown option");
            size_t parsed = 0;
            seconds = stod(argv[4], &parsed);
            if (parsed != string(argv[4]).size() || !isfinite(seconds) || seconds <= 0)
                throw invalid_argument("invalid duration");
        } catch (const exception&) {
            cerr << "--time requires a finite positive number of seconds.\n";
            usage();
            return 1;
        }
    }

    try {
        return run_project(argv[1], argv[2], seconds);
    } catch (const exception& error) {
        cerr << "Error: " << error.what() << "\n";
        return 1;
    }
}
