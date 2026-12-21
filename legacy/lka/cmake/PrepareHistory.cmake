# The top-level SHA-256 guard pins the only supported 2025 input. Keep the
# archived branch logic in one place and generate the adapter in the build tree.
file(READ "${ARCHIVE_SOURCE}" body)
string(FIND "${body}" "#define ON" begin)
string(FIND "${body}" "void lane_reset(void);" prototypes)
string(FIND "${body}" "int main()" entry)
if(begin LESS 0 OR prototypes LESS begin OR entry LESS prototypes)
    message(FATAL_ERROR "Unexpected historical source layout")
endif()
math(EXPR size "${prototypes}-${begin}")
string(SUBSTRING "${body}" ${begin} ${size} globals)
string(SUBSTRING "${body}" ${entry} -1 methods)
set(body "${globals}\n${methods}")
macro(lka_bind from to)
    string(FIND "${body}" "${from}" hit)
    if(hit EQUAL -1)
        message(FATAL_ERROR "Missing archived expression: ${from}")
    endif()
    string(REPLACE "${from}" "${to}" body "${body}")
endmacro()
# Generated member functions live inside one Playback object per execution.
# Offline hooks are never visible to the SDK link check.
lka_bind("int main()" "int execute()")
lka_bind("SimOneAPI::" "")
lka_bind("UtilDriver::calculateSteering" "recordedSteering")
lka_bind("std::cout" "diagnostic")
# Explicit boundaries on undefined inputs. Non-physical raw outputs remain
# visible for comparison. They are NEVER sent to a vehicle or to the SDK.
lka_bind("pObstacle->obstacle[potentialObstacleIndex]" "candidate(*pObstacle, potentialObstacleIndex)")
lka_bind("std::abs((minDistance - defaultDistance)) / (obstacleSpeed - mainVehicleSpeed)"
         "signedTTC(minDistance, defaultDistance, obstacleSpeed - mainVehicleSpeed)")
lka_bind("/ (float)minDistance" "/ positiveGap(minDistance)")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/generated/historical.inc" "${body}")
