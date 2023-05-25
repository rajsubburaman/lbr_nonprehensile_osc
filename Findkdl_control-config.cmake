# Searches for KDL ROS CONTROL includes and library files, including Addons.
#
# Sets the variables
#   KDL_ROS_CTRL_FOUND
#   KDL_ROS_CTRL_INCLUDE_DIR
#   KDL_ROS_CTRL_LIBRARY


SET (KDL_CTRL_FOUND FALSE)
SET


FIND_PATH (KDL_CTRL_INCLUDE_DIR kdl_control/kdl_control.h	
	HINTS
	$ENV{HOME}/Documents/PostDoc_PRISMA/FastRobotInterface/third_party	
	/usr/local/include
	/usr/include
	)
	
FIND_LIBRARY (KDL_CTRL_LIBRARY NAMES kdl_control
		PATHS		
		/usr/local/lib
		/usr/lib
		$ENV{HOME}/Documents/PostDoc_PRISMA/FastRobotInterface/build/third_party/kdl_control	
		)
		
IF (NOT KDL_CTRL_LIBRARY)
	MESSAGE (ERROR "Could not find KDL_CONTROL")
ENDIF (NOT KDL_CTRL_LIBRARY)

IF (KDL_CTRL_INCLUDE_DIR AND KDL_CTRL_LIBRARY)
	SET (KDL_CTRL_FOUND TRUE)
ENDIF (KDL_CTRL_INCLUDE_DIR AND KDL_CTRL_LIBRARY)

IF (KDL_CTRL_FOUND TRUE)
	MESSAGE(STATUS "Found KDL CONTROL: ${KDL_CTRL_LIBRARY}")
ENDIF (KDL_CTRL_FOUND)
