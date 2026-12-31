project(vmxpiVendordep)

include(SubDirList)
include(CompileWarnings)
include(AddTest)

if(WITH_JAVA)
    include(UseJava)

    file(GLOB_RECURSE JAVA_SOURCES src/main/java/*.java)
    add_jar(
        vmxpiVendordep_jar
        ${JAVA_SOURCES}
        INCLUDE_JARS
            hal_jar
            ntcore_jar
            cscore_jar
            cameraserver_jar
            wpimath_jar
            wpiunits_jar
            wpiutil_jar
            wpilibj_jar
        OUTPUT_NAME vmxpiVendordep
        OUTPUT_DIR ${WPILIB_BINARY_DIR}/${java_lib_dest}
    )
    set_property(TARGET vmxpiVendordep_jar PROPERTY FOLDER "java")

    install_jar(vmxpiVendordep_jar DESTINATION ${java_lib_dest})
    install_jar_exports(
        TARGETS vmxpiVendordep_jar
        FILE vmxpiVendordep_jar.cmake
        DESTINATION share/vmxpiVendordep
    )
endif()

if(WITH_JAVA_SOURCE)
    include(UseJava)
    include(CreateSourceJar)
    add_source_jar(
        vmxpiVendordep_src_jar
        BASE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/src/main/java
        OUTPUT_NAME vmxpiVendordep-sources
        OUTPUT_DIR ${WPILIB_BINARY_DIR}/${java_lib_dest}
    )
    set_property(TARGET vmxpiVendordep_src_jar PROPERTY FOLDER "java")

    install_jar(vmxpiVendordep_src_jar DESTINATION ${java_lib_dest})
endif()

file(GLOB_RECURSE vmxpiVendordep_native_src src/main/native/cpp/*.cpp)
add_library(vmxpiVendordep ${vmxpiVendordep_native_src})
set_target_properties(vmxpiVendordep PROPERTIES DEBUG_POSTFIX "d")
set_property(TARGET vmxpiVendordep PROPERTY FOLDER "libraries")

target_compile_features(vmxpiVendordep PUBLIC cxx_std_20)
wpilib_target_warnings(vmxpiVendordep)
target_link_libraries(vmxpiVendordep wpilibc)

target_include_directories(
    vmxpiVendordep
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/main/native/include>
        $<INSTALL_INTERFACE:${include_dest}/vmxpiVendordep>
)

install(TARGETS vmxpiVendordep EXPORT vmxpivendordep)
export(TARGETS vmxpiVendordep FILE vmxpivendordep.cmake NAMESPACE vmxpivendordep::)
install(DIRECTORY src/main/native/include/ DESTINATION "${include_dest}/vmxpiVendordep")

configure_file(vmxpivendordep-config.cmake.in ${WPILIB_BINARY_DIR}/vmxpivendordep-config.cmake)
install(FILES ${WPILIB_BINARY_DIR}/vmxpivendordep-config.cmake DESTINATION share/vmxpiVendordep)
install(EXPORT vmxpivendordep DESTINATION share/vmxpiVendordep)

if(WITH_TESTS)
    wpilib_add_test(vmxpiVendordep src/test/native/cpp)
    target_include_directories(vmxpiVendordep_test PRIVATE src/test/native/include)
    target_link_libraries(vmxpiVendordep_test vmxpiVendordep googletest)
endif()
