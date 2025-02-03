#include "../../include/utils/lut.hh"

LUT::LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name, const string &setpoints2Name){
    this-> table = csv2vector(pkgPath+"/data/"+tableName+".csv");
    this-> setpoints1 = csv2vector(pkgPath+"/data/"+setpoints1Name+".csv");
    this-> setpoints2 = csv2vector(pkgPath+"/data/"+setpoints2Name+".csv");
    this-> lut = interpolant("lut", "bspline", {setpoints1, setpoints2}, {table});
    this-> is_fx = true;
}

LUT::LUT(const string &pkgPath, const string &tableName, const string &setpoints1Name){
    this-> table = csv2vector(pkgPath+"/data/"+tableName+".csv");
    this-> setpoints1 = csv2vector(pkgPath+"/data/"+setpoints1Name+".csv");
    this-> lut = interpolant("lut", "bspline", {setpoints1}, {table});
    this-> is_fx = false;
}

double LUT::compute(const double v1, const double v2){
    DM setpoints;

    if(is_fx) setpoints = DMVector{v1, v2};
    else setpoints = DMVector{v1};

    DM result = lut(setpoints)[0]; 
    return result.scalar();
}

/*Auxiliar Function*/
vector<double> LUT::csv2vector(const string &filepath) {
    vector<double> table;

    ifstream file(filepath);
    if (!file.is_open()) {
        cerr <<" Error opening file: " << filepath << endl;
    }

    string line;
    while (getline(file, line)) {
        vector<double> values;
        size_t pos = 0;
        while ((pos = line.find(',', pos)) != string::npos) {
            line.replace(pos, 1, " ");
            pos++;
        }
        pos = 0;
        while ((pos = line.find("NaN", pos)) != string::npos) {
            line.replace(pos, 3, "0");
            cout << "NaN found at pos " << pos << endl;
            pos += 1;
        }

        istringstream string_values(line);
        double value;
        while (string_values >> value) {
            table.push_back(value);
        }
    }
    return table;
}
