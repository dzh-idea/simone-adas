# Keep all parking samples, the controller sweep and regression measurements
# in the JUnit evidence. CTest otherwise cuts successful cases at 1024 bytes.
set(CTEST_CUSTOM_MAXIMUM_PASSED_TEST_OUTPUT_SIZE 131072)
set(CTEST_CUSTOM_MAXIMUM_FAILED_TEST_OUTPUT_SIZE 262144)
