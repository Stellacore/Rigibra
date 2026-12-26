#
# MIT License
#
# Copyright (c) 2024 Stellacore Corporation
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#

##
## -- CMake source code tree
##


# create CMake library target
add_library(${${aProjName}LibName}
	STATIC
	)

# list of sources on which library depends
target_sources(${${aProjName}LibName}
	PRIVATE
		Rigibra.cpp

	)

target_compile_definitions(${${aProjName}LibName}
	PUBLIC
		Rigibra_Project_Version=\"${aProjVersion}\"
		Rigibra_Source_Identity=\"${aSourceIdentity}\"
	)

target_compile_options(${${aProjName}LibName}
	PRIVATE
		$<$<CXX_COMPILER_ID:Clang>:${BUILD_FLAGS_FOR_CLANG}>
		$<$<CXX_COMPILER_ID:GNU>:${BUILD_FLAGS_FOR_GCC}>
		$<$<CXX_COMPILER_ID:MSVC>:${BUILD_FLAGS_FOR_VISUAL}>
	)

target_include_directories(${${aProjName}LibName}
	PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
		$<INSTALL_INTERFACE:include/${aProjName}>
	PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}
	)

target_link_libraries(
	${${aProjName}LibName}
	PUBLIC
		Engabra::Engabra
	)

# install the library
install(
	TARGETS
		${${aProjName}LibName}
	EXPORT ExportTargetsName
	DESTINATION
		${CMAKE_INSTALL_LIBDIR}
	)


# Alias for use in downstream CMakeLists
add_library(${aProjName}::${aProjName} ALIAS ${${aProjName}LibName})

