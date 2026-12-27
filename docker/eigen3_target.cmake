# FCL links to the target Eigen3::Eigen. The package's own cmake/FindEigen3.cmake hides Eigen's
# configuration file and does not define that target (upstream issue 4), so it is defined here.
find_package(Eigen3 CONFIG REQUIRED)
