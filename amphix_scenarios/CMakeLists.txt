cmake_minimum_required(VERSION 3.8)
project(amphix_scenarios)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(XACRO_EXECUTABLE xacro REQUIRED)

# asr_sdm: the OBJ meshes and asr_sdm.scn are generated at build time from the STEP
# models (below) and the URDF by tools/asr_sdm_urdf2scn.py; they are not kept in the
# source tree. STLs in data/asr_sdm/meshes, if any, are converted too.
set(ASR_SDM_SRC ${CMAKE_CURRENT_SOURCE_DIR}/data/asr_sdm)
set(ASR_SDM_GEN ${CMAKE_CURRENT_BINARY_DIR}/asr_sdm_gen)
set(ASR_SDM_URDF ${ASR_SDM_GEN}/asr_sdm.urdf)
set(ASR_SDM_SCN ${ASR_SDM_GEN}/scenarios/asr_sdm.scn)
set(ASR_SDM_STAMP ${ASR_SDM_GEN}/meshes.stamp)
file(GLOB ASR_SDM_STLS CONFIGURE_DEPENDS ${ASR_SDM_SRC}/meshes/*.stl)
file(GLOB ASR_SDM_XACROS CONFIGURE_DEPENDS ${ASR_SDM_SRC}/urdf/*.xacro)

# Meshes made from CAD: each data/asr_sdm/cad/<stem>.stp is tessellated by
# tools/step2obj.py into meshes/<stem>.obj with a colour texture <stem>.png (the STEP
# part colours) and <stem>.stl for the URDF. <stem> must be the mesh name the URDF uses;
# cad/frames.txt places STEP models that are not in their link frame, and
# cad/hidden_parts.txt lists parts hidden inside a model, left out of its mesh.
file(GLOB ASR_SDM_STEPS CONFIGURE_DEPENDS ${ASR_SDM_SRC}/cad/*.stp)
set(ASR_SDM_FRAMES ${ASR_SDM_SRC}/cad/frames.txt)
set(ASR_SDM_HIDDEN ${ASR_SDM_SRC}/cad/hidden_parts.txt)
set(ASR_SDM_CAD_GEN ${CMAKE_CURRENT_BINARY_DIR}/asr_sdm_cad)
set(ASR_SDM_CAD_OUTPUTS "")
set(ASR_SDM_COPY_CAD "")
if(ASR_SDM_STEPS)
  set(ASR_SDM_GMSH_PYTHON ${Python3_EXECUTABLE} CACHE FILEPATH
      "Python interpreter with the gmsh and numpy modules, for tools/step2obj.py")
  execute_process(COMMAND ${ASR_SDM_GMSH_PYTHON} -c "import gmsh, numpy"
                  RESULT_VARIABLE ASR_SDM_GMSH_FOUND OUTPUT_QUIET ERROR_QUIET)
  if(NOT ASR_SDM_GMSH_FOUND EQUAL 0)
    message(FATAL_ERROR "${ASR_SDM_GMSH_PYTHON} cannot import gmsh and numpy, needed to "
            "tessellate data/asr_sdm/cad/*.stp. Install them (sudo apt install python3-gmsh) "
            "or pass -DASR_SDM_GMSH_PYTHON=<python that has them>.")
  endif()
  foreach(step ${ASR_SDM_STEPS})
    get_filename_component(stem ${step} NAME_WE)
    set(outs ${ASR_SDM_CAD_GEN}/${stem}.obj ${ASR_SDM_CAD_GEN}/${stem}.png ${ASR_SDM_CAD_GEN}/${stem}.stl)
    add_custom_command(
      OUTPUT ${outs}
      COMMAND ${CMAKE_COMMAND} -E make_directory ${ASR_SDM_CAD_GEN}
      COMMAND ${ASR_SDM_GMSH_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/tools/step2obj.py ${step} ${ASR_SDM_CAD_GEN}
              --frames ${ASR_SDM_FRAMES} --hidden ${ASR_SDM_HIDDEN}
      DEPENDS ${step} ${CMAKE_CURRENT_SOURCE_DIR}/tools/step2obj.py ${ASR_SDM_FRAMES} ${ASR_SDM_HIDDEN}
      COMMENT "Tessellating ${stem}.stp into a textured OBJ"
      VERBATIM
    )
    list(APPEND ASR_SDM_CAD_OUTPUTS ${outs})
  endforeach()
  set(ASR_SDM_COPY_CAD COMMAND ${CMAKE_COMMAND} -E copy ${ASR_SDM_CAD_OUTPUTS} ${ASR_SDM_GEN}/data/asr_sdm/meshes)
endif()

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
  COMMAND ${CMAKE_COMMAND} -E make_directory ${ASR_SDM_GEN}/data/asr_sdm/meshes ${ASR_SDM_GEN}/scenarios
  ${ASR_SDM_COPY_CAD}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/asr_sdm_urdf2scn.py
          ${ASR_SDM_URDF} ${ASR_SDM_SRC}/meshes ${ASR_SDM_GEN}/data/asr_sdm ${ASR_SDM_SCN}
  COMMAND ${CMAKE_COMMAND} -E touch ${ASR_SDM_STAMP}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/asr_sdm_urdf2scn.py ${ASR_SDM_URDF} ${ASR_SDM_STLS}
          ${ASR_SDM_CAD_OUTPUTS}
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

# Fish model of asr_sdm_fish.scn and asr_sdm_wreck.scn: the mesh and its texture are generated
# at build time by tools/fish_gen.py into data/fish/; they are not kept in the source tree.
set(FISH_GEN ${CMAKE_CURRENT_BINARY_DIR}/fish_gen)
set(FISH_STAMP ${FISH_GEN}/fish.stamp)
add_custom_command(
  OUTPUT ${FISH_STAMP}
  COMMAND ${CMAKE_COMMAND} -E rm -rf ${FISH_GEN}/data
  COMMAND ${CMAKE_COMMAND} -E make_directory ${FISH_GEN}/data
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/fish_gen.py ${FISH_GEN}/data
  COMMAND ${CMAKE_COMMAND} -E touch ${FISH_STAMP}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/fish_gen.py
  COMMENT "Generating the fish mesh and texture"
  VERBATIM
)
add_custom_target(fish_generated ALL DEPENDS ${FISH_STAMP})

# Generated files left in the source tree by a manual run of the scripts are not installed.
install(
  DIRECTORY launch scenarios data
  DESTINATION share/${PROJECT_NAME}
  REGEX "/scenarios/asr_sdm\\.scn$" EXCLUDE
  REGEX "/data/asr_sdm/meshes/.*\\.obj$" EXCLUDE
  REGEX "/data/asr_sdm/cad$" EXCLUDE
  REGEX "/data/wreck$" EXCLUDE
  REGEX "/data/fish$" EXCLUDE
)
install(
  DIRECTORY ${ASR_SDM_GEN}/data ${ASR_SDM_GEN}/scenarios ${WRECK_GEN}/data ${FISH_GEN}/data
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
