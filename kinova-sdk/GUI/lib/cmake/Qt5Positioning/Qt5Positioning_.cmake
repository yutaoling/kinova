
add_library(Qt5:: MODULE IMPORTED)

_populate_Positioning_plugin_properties( RELEASE "position/libqtposition_positionpoll.so")

list(APPEND Qt5Positioning_PLUGINS Qt5::)
