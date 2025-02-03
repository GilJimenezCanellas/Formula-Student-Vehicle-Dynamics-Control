#ifndef LUT_HH
#define LUT_HH

#include <casadi/casadi.hpp>
#include <iostream>
#include <vector>
#include <ros/ros.h>
#include <string>

using namespace std;
using namespace casadi;

class LUT{
  private:
    vector<double> table, setpoints1, setpoints2;
    vector<double> csv2vector(const string &filepath);
    Function lut;
    bool is_fx;
  public:
    LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name);
    LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name, const string &setpoints2Name);
    double compute(const double v1, const double v2 = 0.0);
};

#endif //LUT_HH