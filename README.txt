First wrote the pddl to make sure plan works

ros2 run plan_solver_py plan_solver -o $(pwd)/loop_sequence_domain.pddl  -f $(pwd)/loop_sequence_problem.pddl

plan i got 

-------------------------------------------------
0||0 --- move robot1 location1 location2 --- SON: 1||0
-------------------------------------------------
1||0 --- move robot1 location2 location3 --- SON: 2||0
-------------------------------------------------
2||0 --- move robot1 location3 location1 --- SON: 3||0
-------------------------------------------------
3||0 --- all_locations_visited --- SON: 4||-1
-------------------------------------------------

counter: 3, close_list_size: 4, open_list_size: 4
Time taken by function: 0 milliseconds


build command to run in debug
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Debug --allow-overriding pddl2cpp pddl_parser plan_solver_py
