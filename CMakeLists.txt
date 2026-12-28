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
## -- CMake build system description
##

# cmake_minimum_required(VERSION 3.13)
cmake_minimum_required(VERSION 3.30)

set(theProjName "Rigibra")
set(theProjVersion "0.1.1")  # set based on features, updates and patches
set(theProjLibName Rigibra)
set(theProjHdrName RigibraHeaders)
set(theProjTitle "Rigibra - RIGId body algeBRA package")
set(theProjDescription
	[[
	The Rigibra library provides C++ structures, classes and algorithms
	for representing and manipulating rigid body orientation and dynamics.
	]]
	)
set(theProjVendor "https://github.com/Stellacore")
set(theProjMaintainer "https://github.com/Stellacore/${theProjName}")

message("####==== theProjName: ${theProjName}")
message("####==== theProjLibName: ${theProjLibName}")
message("####==== theProjHdrName: ${theProjHdrName}")

# Get source code identifier (e.g. hash code from git repo)
include(./cmake/func_setReleaseTag.cmake)
setReleaseTag(theSourceIdentity)

project(${theProjName}
	VERSION
		${theProjVersion}
	DESCRIPTION
		"${theProjTitle} id:${theSourceIdentity}"
	LANGUAGES
		CXX
	)

message("### CMAKE_MAJOR_VERSION: " ${CMAKE_MAJOR_VERSION})
message("### CMAKE_MINOR_VERSION: " ${CMAKE_MINOR_VERSION})
message("### CMAKE_PATCH_VERSION: " ${CMAKE_PATCH_VERSION})
message("### CMAKE_TWEAK_VERSION: " ${CMAKE_TWEAK_VERSION})

message("### PROJECT_NAME: " ${PROJECT_NAME})
message("### PROJECT_VERSION: " ${PROJECT_VERSION})
message("### PROJECT_DESCRIPTION: " ${PROJECT_DESCRIPTION})


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


set(BUILD_FLAGS_FOR_CLANG
	""
	)
set(BUILD_FLAGS_FOR_GCC
	#
	-pthread
	-fomit-frame-pointer
	-fno-operator-names
	-fstrict-enums
	#
	-Wc++11-compat
	-Wall
	-Wextra
	-Wuninitialized
	-Winit-self
	-fno-nonansi-builtins
	-pedantic-errors
	#
	-fmax-errors=1  # keep template error message generation under control
	-Wno-psabi  # work around bug in -std=c++17 at GCC 10.1
	)
set(BUILD_FLAGS_FOR_VISUAL
	""
	)

find_package(Engabra REQUIRED NO_MODULE)
message(Engabra Found: ${Engabra_FOUND})
message(Engabra Version: ${Engabra_VERSION})

##
## -- configure packaging utilities
##

# Needs to be included first for use in subdir CMakeLists.txt files
include(GNUInstallDirs) # creates/sets CMAKE_INSTALL_<dir>


##
## -- project source tree description
##


## -- Inform CMake about project tree

# ===
# === Documentation
# ===

add_subdirectory(doc) # project reference documentation

# ===
# === Library
# ===

add_subdirectory(include) # project library public interface (e.g. c++ headers)
add_subdirectory(src) # project source code

# ===
# === Tests
# ===

option(BUILD_TESTING "Enable project unit testing" ON)
option(BUILD_VNV "Enable independent project verify and validate" ON)

# unit test capabilities
if (BUILD_TESTING)
	include(CTest)
	enable_testing()
	add_subdirectory(test) # developer unit tests (check source code operation)
endif()

# ===
# === Demonstrations
# ===

#add_subdirectory(demo) # demonstration/example code

# ===
# === Create cmake files that can be used to import into another project
# ===

install(
	EXPORT ExportTargetsName
	DESTINATION
		${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
	NAMESPACE
		${PROJECT_NAME}::
	)

# independent project verification and validation
if (BUILD_VNV)
#	add_subdirectory(vnv) # use-case verifcation and validation tests
endif()


# ===
# === Packaging
# ===

# CMake configuration file packaging
## add_subdirectory(cmake) # generate .cmake files for downstream use

##
## -- CMake configuration utilities
##

message("####==== ${PROJECT_NAME}_VERSION: ${${PROJECT_NAME}_VERSION}")
set_property(
	TARGET ${PROJECT_NAME}
	PROPERTY VERSION ${${PROJECT_NAME}_VERSION}
	)
set_property(
	TARGET ${PROJECT_NAME}
	PROPERTY VERSION INTERFACE_${PROJECT_NAME}_MAJOR_VERSION 1
	)
set_property(
	TARGET ${PROJECT_NAME}
	APPEND PROPERTY COMPATIBLE_INTERFACE_STRING ${PROJECT_NAME}_MAJOR_VERSION
	)

##
## -- Distribution packages
##

# Override default install location for testing this package
# In general default (no command here) will install to /usr/{lib,bin,...}
# - but here, set package to sandbox location for easier/safer testing
# set (DEB_PACKAGE_ROOT "/tmpLocal/${PROJECT_NAME}")
# - default is "/usr" (e.g. for system packages)
# - specify explicitly as "/usr/local" as a developer local package
# - extract from command line
set(DEB_PACKAGE_ROOT "${CMAKE_INSTALL_PREFIX}")
set(CPACK_PACKAGING_INSTALL_PREFIX "${DEB_PACKAGE_ROOT}")

# Specify generic cross-package distribuation properties
# set(CPACK_PACKAGE_NAME ${PROJECT_NAME}) # same as default
set(CPACK_PACKAGE_VENDOR "${theProjVendor}")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "${PROJECT_DESCRIPTION}")
set(CPACK_PACKAGE_DESCRIPTION "${theProjDescription}")
set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(CPACK_PACKAGE_VERSION_TWEAK ${PROJECT_VERSION_TWEAK})


# list of packages to create (e.g. "DEB;RPM;...") if all tools installed
set(CPACK_GENERATOR "DEB")

	# == Debian package

	set(CPACK_PACKAGING_INSTALL_PREFIX "${DEB_PACKAGE_ROOT}")
	# Set package(Generator) specific characteristics
	set(CPACK_DEBIAN_PACKAGE_MAINTAINER "${theProjMaintainer}")
	# -- deps:
	set(APT_PACKAGE_DEPLIST
	#	"libeigen3-dev (>= ${EigenVersion}) \
		"engabra (>= 0.2.0) \
		"
		)
	set(CPACK_DEBIAN_PACKAGE_DEPENDS ${APT_PACKAGE_DEPLIST})

message("###")
message("### CMAKE_INSTALL_LIBDIR: " ${CMAKE_INSTALL_LIBDIR})
message("### CMAKE_INSTALL_BINDIR: " ${CMAKE_INSTALL_BINDIR})
message("### CMAKE_INSTALL_INCLUDEDIR: " ${CMAKE_INSTALL_INCLUDEDIR})
message("### CMAKE_INSTALL_DOCDIR: " ${CMAKE_INSTALL_DOCDIR})
message("###")
message("### CMAKE_INSTALL_FULL_LIBDIR: " ${CMAKE_INSTALL_FULL_LIBDIR})
message("### CMAKE_INSTALL_FULL_BINDIR: " ${CMAKE_INSTALL_FULL_BINDIR})
message("### CMAKE_INSTALL_FULL_INCLUDEDIR: " ${CMAKE_INSTALL_FULL_INCLUDEDIR})
message("### CMAKE_INSTALL_FULL_DOCDIR: " ${CMAKE_INSTALL_FULL_DOCDIR})
message("###")
message("### DEB_PACKAGE_ROOT: " ${DEB_PACKAGE_ROOT})
message("###")


# Must be included after the package variables are set
include(CPack)


