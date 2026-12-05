#include "session_input.hpp"
#include <iostream>

int main(int argc, char** argv) {
  try {
    ba_session::Input input(argv[1]);
    if (argc > 2) {
      auto output = ba_session::new_output(input, argv[2], "test");
      ba_session::Poses relative;
      const Eigen::Matrix4d anchor = input.poses.front().inverse();
      for (const auto& pose : input.poses) relative.push_back(anchor * pose);
      ba_session::finish(input, relative, output, true);
    }
    std::cout << input.poses.size() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
