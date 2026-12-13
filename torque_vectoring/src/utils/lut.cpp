#include "../../include/utils/lut.hh"
#include <iostream>

LUT::LUT(const std::string &pkgPath,
         const std::string &tableName,
         const std::string &setpoints1Name,
         const std::string &setpoints2Name)
{
    this->table = csv2vector(pkgPath + "/data/" + tableName + ".csv");
    this->setpoints1 = csv2vector(pkgPath + "/data/" + setpoints1Name + ".csv");
    this->setpoints2 = csv2vector(pkgPath + "/data/" + setpoints2Name + ".csv");
    this->lut = casadi::interpolant("lut", "bspline", {setpoints1, setpoints2}, {table});
    this->is2D = true;
}

LUT::LUT(const std::string &pkgPath, const std::string &tableName, const std::string &setpoints1Name)
{
    this->table = csv2vector(pkgPath + "/data/" + tableName + ".csv");
    this->setpoints1 = csv2vector(pkgPath + "/data/" + setpoints1Name + ".csv");
    this->lut = casadi::interpolant("lut", "bspline", {setpoints1}, {table});
    this->is2D = false;
}

double LUT::compute(const double v1, const double v2)
{
    casadi::DM setpoints;

    if (is2D)
        setpoints = casadi::DMVector{v1, v2};
    else
        setpoints = casadi::DMVector{v1};

    casadi::DM result = lut(setpoints)[0];
    return result.scalar();
}

/*Auxiliar Function*/
std::vector<double> LUT::csv2vector(const std::string &filepath)
{
    std::vector<double> table;

    std::ifstream file(filepath);
    if (!file.is_open())
    {
        std::cerr << " Error opening file: " << filepath << std::endl;
    }

    std::string line;
    while (getline(file, line))
    {
        std::vector<double> values;
        size_t pos = 0;
        while ((pos = line.find(',', pos)) != std::string::npos)
        {
            line.replace(pos, 1, " ");
            pos++;
        }
        pos = 0;
        while ((pos = line.find("NaN", pos)) != std::string::npos)
        {
            line.replace(pos, 3, "0");
            std::cout << "NaN found at pos " << pos << std::endl;
            pos += 1;
        }

        std::istringstream string_values(line);
        double value;
        while (string_values >> value)
        {
            table.push_back(value);
        }
    }
    return table;
}