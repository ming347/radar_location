#ifndef __LDRALGORITHM_H__
#define __LDRALGORITHM_H__

#include <vector>
#include <algorithm>
#include <cmath>
#include "pavo2_types.h"
//#include "AlgoLine.h"

using namespace std;


const int INTENSITY_THRESHOLD_TABLE_LENGTH = 24;
const int INTENSITY_MAX = 2000;
const int FILTER_WINDOW_SIZE = 5;

class LdrAlgorithm
{
public:
    LdrAlgorithm();
    void InitTables();

    void HighRelectivityPreProcess(pavo_response_scan_t* points, int size);
    void HighRelectivityFilter(pavo_response_scan_t* points, int size);

    static float AngleCos(float A1, float B1, float A2, float B2);

private:
    std::vector<float> intensity_threshold_table_;

    std::vector<double> cos_lookup_table_;
    std::vector<double> sin_lookup_table_;
};

#endif // __LDRALGORITHM_H__
