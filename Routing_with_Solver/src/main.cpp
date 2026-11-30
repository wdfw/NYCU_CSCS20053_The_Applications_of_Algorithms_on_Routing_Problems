#include "router.hpp"

#include <iostream>
#include <fstream>
#include <algorithm>
#include <utility>
#include <string>
#include <cassert>
#include <chrono>
#include <cstdlib>

//要注意LD_LIBRARY_PATH
using namespace std ; 
int main(int argc, char **argv){
    assert(argc >= 3 && "Usage: ./Lab3 <inputFile> <outputFile>");
    Router router;

    //Part 1: Parse the input file
    std::ifstream specStream(argv[1]);
    assert(specStream.is_open() && "Failed to open spec file");
    router.readCircuitSpec(specStream, argv[1]);
    specStream.close();

    //The loop would be break when the readSolverResult return true, and you can decide when to break 
    for(int i = 0; ; i++){
        cout << "Iteration: " << 1+i << "\n" ;
        //Part 2: initial the graph 
        router.generateGraph();
        
        // //Part 3: Generate the clause file and put into the solver
        std::ofstream clauseStream("clause.sat");
        assert(clauseStream.is_open() && "Failed to open clause file");
        router.generateClauses(clauseStream);
        clauseStream.close();


        // 解除open-wbo當作lib的問題, 
        // LD_LIBRARY_PATH=/tmp/mcell-gmp-compat ./lib/open-wbo clause.sat > sat_result.txt的指令要額外處理
        // solver要保存可以調整的指令
        // viaSoftWeight要改成 輸入檔案的via_cost

        // //Part 4: Run the solver 
        std::string command = router.getSysCommand(i);
        if (argc >= 5) {
            command = std::string("./open-wbo ") + argv[4] + " clause.sat > sat_result.txt";
        } else if (argc >= 4) {
            command = std::string("./open-wbo ") + argv[3] + " clause.sat > sat_result.txt";
        }

        cout << "Input Command: " << command.c_str() << "\n" ; 
        const auto solverStartTime = std::chrono::steady_clock::now();
        std::system(command.c_str());
// return 0;
        const auto solverEndTime = std::chrono::steady_clock::now();
        const std::chrono::duration<double> solverElapsedTime = solverEndTime - solverStartTime;
        cout << "Solved\n" ; 
        cout << "Solver execution time: " << solverElapsedTime.count() << " seconds\n";

        const char* solverOnly = std::getenv("MCELL_SOLVER_ONLY");
        if (solverOnly != nullptr && solverOnly[0] != '\0' && solverOnly[0] != '0') {
            return 0;
        }

        //Part 5: read the solver's result
        std::ifstream solverResultStream("sat_result.txt");
        assert(solverResultStream.is_open() && "Failed to open solver result file");
        bool flag = router.readSolverResult(solverResultStream, i);
        solverResultStream.close();

break;

        if(flag) break;
    }

    //Part 6: Validate routing and report cost
    router.validateAndReportRouting();

    //Part 7: Print the result
    std::ofstream outFile(argv[2]);
    assert(outFile.is_open() && "Failed to open output file");
    router.printRoutingResult(outFile);
    outFile.close();

    return 0;
}
