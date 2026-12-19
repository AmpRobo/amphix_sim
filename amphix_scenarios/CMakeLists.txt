cmake_minimum_required(VERSION 3.8)
project(amphix_scenarios)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(XACRO_EXECUTABLE xacro REQUIRED)

# asr_sdm: the OBJ meshes and asr_sdm.scn are generated from the URDF and its STL
# meshes at build time by tools/asr_sdm_urdf2scn.py; they are not kept in the source tree.
set(ASR_SDM_SRC ${CMAKE_CURRENT_SOURCE_DIR}/data/asr_sdm)
set(ASR_SDM_GEN ${CMAKE_CURRENT_BINARY_DIR}/asr_sdm_gen)
set(ASR_SDM_URDF ${ASR_SDM_GEN}/asr_sdm.urdf)
set(ASR_SDM_SCN ${ASR_SDM_GEN}/scenarios/asr_sdm.scn)
set(ASR_SDM_STAMP ${ASR_SDM_GEN}/meshes.stamp)
file(GLOB ASR_SDM_STLS CONFIGURE_DEPENDS ${ASR_SDM_SRC}/meshes/*.stl)
file(GLOB ASR_SDM_XACROS CONFIGURE_DEPENDS ${ASR_SDM_SRC}/urdf/*.xacro)

add_custom_command(
  OUTPUT ${ASR_SDM_URDF}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${ASR_SDM_GEN}
  COMMAND ${XACRO_EXECUTABLE} ${ASR_SDM_SRC}/urdf/asr_sdm_wrapper.urdf.xacro -o ${ASR_SDM_URDF}
  DEPENDS ${ASR_SDM_XACROS}
  COMMENT "Expanding asr_sdm URDF"
  VERBATIM
)
add_custom_command(
  OUTPUT ${ASR_SDM_SCN} ${ASR_SDM_STAMP}
  # Start clean, so meshes whose STL was removed do not linger and get installed.
  COMMAND ${CMAKE_COMMAND} -E rm -rf ${ASR_SDM_GEN}/data
  COMMAND ${CMAKE_COMMAND} -E make_directory ${ASR_SDM_GEN}/data/asr_sdm ${ASR_SDM_GEN}/scenarios
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/asr_sdm_urdf2scn.py
          ${ASR_SDM_URDF} ${ASR_SDM_SRC}/meshes ${ASR_SDM_GEN}/data/asr_sdm ${ASR_SDM_SCN}
  COMMAND ${CMAKE_COMMAND} -E touch ${ASR_SDM_STAMP}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/asr_sdm_urdf2scn.py ${ASR_SDM_URDF} ${ASR_SDM_STLS}
  COMMENT "Generating asr_sdm OBJ meshes and asr_sdm.scn"
  VERBATIM
)
add_custom_target(asr_sdm_generated ALL DEPENDS ${ASR_SDM_SCN} ${ASR_SDM_STAMP})

# Wreck site of asr_sdm_wreck.scn: meshes, textures and ground truth are generated at
# build time by tools/wreck_gen.py into data/wreck/; they are not kept in the source tree.
set(WRECK_GEN ${CMAKE_CURRENT_BINARY_DIR}/wreck_gen)
set(WRECK_STAMP ${WRECK_GEN}/wreck.stamp)
add_custom_command(
  OUTPUT ${WRECK_STAMP}
  COMMAND ${CMAKE_COMMAND} -E rm -rf ${WRECK_GEN}/data
  COMMAND ${CMAKE_COMMAND} -E make_directory ${WRECK_GEN}/data
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/wreck_gen.py ${WRECK_GEN}/data
  COMMAND ${CMAKE_COMMAND} -E touch ${WRECK_STAMP}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/wreck_gen.py
  COMMENT "Generating the wreck site meshes, textures and ground truth"
  VERBATIM
)
add_custom_target(wreck_generated ALL DEPENDS ${WRECK_STAMP})

# Generated files left in the source tree by a manual run of the scripts are not installed.
install(
  DIRECTORY launch scenarios data
  DESTINATION share/${PROJECT_NAME}
  REGEX "/scenarios/asr_sdm\\.scn$" EXCLUDE
  REGEX "/data/asr_sdm/meshes/.*\\.obj$" EXCLUDE
  REGEX "/data/wreck$" EXCLUDE
)
install(
  DIRECTORY ${ASR_SDM_GEN}/data ${ASR_SDM_GEN}/scenarios ${WRECK_GEN}/data
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
