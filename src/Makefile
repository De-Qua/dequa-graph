CXX=g++
CXXFLAGS=-O3 -fopenmp -Wfatal-errors -std=gnu++23 -fPIC `pkg-config --cflags --libs graph-tool-py` -shared
ALL: lib_dequadistance.so

lib_dequadistance.so: dequa_get_dists.cc
	${CXX} ${CXXFLAGS} dequa_get_dists.cc -o lib_dequadistance.so 
