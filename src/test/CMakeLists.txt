cmake_minimum_required(VERSION 3.8)
project(test)

find_package(ament_cmake REQUIRED)

# 安装 Python 节点脚本（需要可执行权限 + shebang）
install(PROGRAMS
  scripts/left_turn.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
