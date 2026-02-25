g++ -std=c++17 -o GeneratePaths GeneratePaths.cpp -I$HOME/ompl_install/include/ompl-1.6 -I/usr/include/eigen3 -L$HOME/ompl_install/lib -lompl -lboost_serialization -lboost_filesystem -lboost_program_options

export LD_LIBRARY_PATH=$HOME/ompl_install/lib:$LD_LIBRARY_PATH

python3 generate_paths.py $1 $2 $3 $4