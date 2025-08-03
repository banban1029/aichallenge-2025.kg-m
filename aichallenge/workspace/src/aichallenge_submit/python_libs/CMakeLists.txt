cmake_minimum_required(VERSION 3.8)
project(python_libs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# pip install を実行するカスタムターゲットを定義
find_package(Python3 REQUIRED)
add_custom_target(pip_install_deps ALL
  COMMAND
    ${Python3_EXECUTABLE} -m pip install osqp scikit-image torch torchvision "transforms3d==0.4.2" "pandas==1.3.5" "numpy==1.26.4" 
  COMMENT "Installing Python dependencies: scikit-image, transforms3d"
  VERBATIM
)

ament_package()

