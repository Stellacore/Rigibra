#===========================================================================
#
# Create the standard *.cmake files for consumers using find_package().
#
#	Usage:
#		include(./cmake/createPackageConfigFiles.cmake)
#		createPackageConfigFiles(${versionCOMPATIBILITY})
#	Where:
#		versionCOMPATIBILITY - same as COMPATIBILITY flag used by the
#		write_basic_package_version_file() function. I.e. one of
#			- <AnyNewerVersion|SameMajorVersion|SameMinorVersion|
#			  SamePatchVersion|SameFullVersion|SemanticVersion|
#			  ExactVersion>
#
#===========================================================================

## -- NOTE: needs to run as a macro in order to use callers variable values
macro(createPackageConfigFiles versionCOMPATIBILITY)

message("versionCOMPATIBILITY: ${versionCOMPATIBILITY}")

#
# Create and install the package "targets file"
#	- {Project}Targets.cmake
#	- {Project}Targets-*.cmake
#
# This installs an inventory and description of all targets for which
#	install(TARGETS ... "EXPORT ${PROJECT_NAME}Targets ...)
# has been used to add the target to the export inventory.
#
# These files identify the build targets and describe their
# dependencies (e.g. what compiler flags each needs, include
# files/directories, link library requirements, etc.)
#
# The resulting file is automatically installed by cmake.
#

	install(
		EXPORT ${PROJECT_NAME}Targets
		DESTINATION
			${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
		#	${CMAKE_INSTALL_DATAROOTDIR}/cmake/${PROJECT_NAME} # .../share
		NAMESPACE
			${PROJECT_NAME}::
		)

#
# Utilize the cmake's package configuration helpers
#

	include(CMakePackageConfigHelpers)

#
# Create the package "config file"
# 	- {Project}Config.cmake file
#
# This is the entry point used by consumer code find_package() call.
# Essentially, just points to the {Project}Targets.cmake file above
#
# The file is generated and installed by helper function:
#	configure_package_config_file()
#
# The resulting files are installed by 'install(FILES...' command below.
#

	# Variable filled here, with result inserted inside xConfig.cmake.in
	set(EXPORT_FILENAME ${PROJECT_NAME}Targets.cmake)
	configure_package_config_file(
		${PROJECT_SOURCE_DIR}/cmake/xConfig.cmake.in  # template
		${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
		INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
		)

#
# Create the configuration "versions file"
#	- {Project}ConfigVersion.cmake
#
# This file provide package version info that a consumer's
# find_package() command will used to evaluate/compare package
# version numbers - i.e. for consumer:
#	find_package(PackageName Ver)
# The contents of this file will be compared against the 'Ver'
# argument value.
#
# The file is generated and installed by helper function:
#	write_basic_package_version_file()
#
# The resulting files are installed by 'install(FILES...' command below.
#

	write_basic_package_version_file(
		${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
		VERSION ${PROJECT_VERSION}
		COMPATIBILITY ${versionCOMPATIBILITY}
		)
#
# Specify to install the "config files" and "version file" generated above.
#

	install(FILES
		${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
		${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
		DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
		)

endmacro()

