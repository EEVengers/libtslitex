
if(${${PROJECT_NAME}_VERSION_AHEAD} EQUAL "0")
    set(DOCS_VERSION ${${PROJECT_NAME}_VERSION_STRING})
else()
    set(DOCS_VERSION ${${PROJECT_NAME}_VERSION_STRING_FULL})
endif()

find_package(Doxygen OPTIONAL)

if(Doxygen_FOUND)

find_package(Sphinx OPTIONAL)

if(Sphinx_FOUND)

set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set(DOXYGEN_GENERATE_HTML NO)
set(DOXYGEN_GENERATE_LATEX NO)
set(DOXYGEN_GENERATE_XML YES)
set(DOXYGEN_GENERATE_TREEVIEW NO)
set(DOXYGEN_DISABLE_INDEX NO)
set(DOXYGEN_CREATE_SUBDIRS NO)
set(DOXYGEN_SEARCHENGINE NO)

doxygen_add_docs(
    doxyxml
    ${TS_SOURCES}
    ${TS_HEADERS}
    ${TS_LIB_HEADERS}
    ${litepcie_SOURCES}
    ${litepcie_HEADERS}
    ${litepcie_INTERFACE_HEADERS}
    ${litepcie_PLATFORM_HEADERS}
    USE_STAMP_FILE
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)

set(DOCS_OUTPUT_PATH ${CMAKE_BINARY_DIR}/artifacts/docs/latest)

sphinx_add_docs(
    docs
    BUILDER html
    DEFINE
        "release=${DOCS_VERSION}"
        "breathe_projects.libtslitex=${DOXYGEN_OUTPUT_DIRECTORY}/xml"
    OUTPUT_DIRECTORY "${DOCS_OUTPUT_PATH}"
    DEPENDS doxyxml
)

configure_file(html/index.html ${CMAKE_BINARY_DIR}/artifacts/docs/index.html COPYONLY)

else() ## Sphinx Not Found
message(STATUS "Documentation cannot be generated: Sphinx not found")
endif()
else() ## Doxygen Not Found
message(STATUS "Documentation cannot be generated: Doxygen not found")
endif()
