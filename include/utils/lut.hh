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
        vector<double> csv2matrix2vector(const string &filepath);
        Function lut;
        bool is2D;
    public:

        /// @brief Constructor for 1D LUT
        /// @param pkgPath 
        /// @param tableName: csv file (without the .csv)
        /// @param setpoints1Name: csv file (without the .csv)
        LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name);

        /// @brief  Constructor for 2D LUT
        /// @param pkgPath 
        /// @param tableName: csv file (without the .csv)
        /// @param setpoints1Name: columns csv file (without the .csv)
        /// @param setpoints2Name: rows csv file (without the .csv)
        LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name, const string &setpoints2Name);

        /// @brief Interpolates the LUT
        /// @param v1 
        /// @param v2: only if 2D LUT
        /// @return the interpolated value
        double compute(const double v1, const double v2=0.0);
};

#endif //LUT_HH