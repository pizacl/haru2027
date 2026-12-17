#include "match.hpp"

int main(int argc, char** argv) {
  if (argc != 3 && argc != 4) {
    std::cerr << "usage: run_match match.xml deliver_front.xml [output_directory]\n";
    return 2;
  }
  try {
    haru27_sim::Match match(argv[1], argv[2], argc == 4 ? argv[3] : "");
    try {
      match.run();
      match.evaluate();
    } catch (...) {
      match.report();
      throw;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
