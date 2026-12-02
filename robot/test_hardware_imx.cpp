
#include <cstdlib>
#include <cstdio>
#include <exception>

int testHardwareImx(double duration, const char* filename);

int main(int argc, char** argv) {
    double duration = argc > 1 ? atof(argv[1]) : 10.0;
    const char* filename =
        argc > 2 ? argv[2] : "hardware_imx.csv";

    try {
        return testHardwareImx(duration, filename);
    }
    catch (const std::exception& e) {
        fprintf(stderr, "[TEST] %s\n", e.what());
        return 1;
    }
}
