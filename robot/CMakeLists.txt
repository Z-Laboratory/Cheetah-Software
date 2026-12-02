include_directories(${CMAKE_BINARY_DIR})
include_directories(${PROJECT_SOURCE_DIR})
include_directories("include/")
include_directories("./")
include_directories("../common/include/")
include_directories("../third-party")
include_directories("../third-party/ParamHandler")
include_directories("../third-party/vectornav/include")
include_directories("../third-party/vectornav/include/vn")
include_directories("../third-party/lord_imu/Include")


include_directories("../lcm-types/cpp")
include_directories("/usr/local/include/lcm/")   # lcm includes
include_directories("../third-party/SOEM/osal")
include_directories("../third-party/SOEM/osal/linux")
include_directories("../third-party/SOEM/oshw")
include_directories("../third-party/SOEM/oshw/linux")

file(GLOB sources "src/*.cpp" "src/rt/*.c"  "src/rt/*.cpp")

add_library(robot SHARED ${sources})
set_property(TARGET robot PROPERTY CXX_STANDARD 17)
set_property(TARGET robot PROPERTY CXX_STANDARD_REQUIRED ON)

target_link_libraries(robot biomimetics pthread lcm inih dynacore_param_handler lord_imu soem)
if(CMAKE_SYSTEM_NAME MATCHES Linux)
target_link_libraries(robot libvnc rt)
endif()


# Direct Inertial Sense SDK integration.
set(IS_SDK_DIR "${CMAKE_SOURCE_DIR}/third-party/inertial-sense-sdk")

target_include_directories(robot PRIVATE
    ${IS_SDK_DIR}/src
    ${IS_SDK_DIR}/src/libusb/libusb
)

target_link_libraries(robot InertialSenseSDK)

set_property(TARGET robot PROPERTY CXX_STANDARD 20)

add_executable(hardware_imx_test test_hardware_imx.cpp)
target_link_libraries(hardware_imx_test robot)
set_property(TARGET hardware_imx_test PROPERTY CXX_STANDARD 20)
