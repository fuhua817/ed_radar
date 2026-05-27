cmake_minimum_required(VERSION 3.16)

set(COMPONENT_REQUIRES 
        nvs_flash
        driver
        ed_common
        ed_software_serial
        ed_log
)

if(CONFIG_ED_RADAR_ENABLE)
    set(COMPONENT_SRCS  "ed_radar.c" 
                    "radar/edq152.c"
                    "radar/edq152_lp.c"
                    "radar/edv163.c"
                    "radar/edv163_ascii.c"
                    "radar/edv11p.c"
    )
    set(COMPONENT_ADD_INCLUDEDIRS   "."
                                    "radar"
    )
else()
    set(COMPONENT_SRCS "")
    set(COMPONENT_ADD_INCLUDEDIRS ".")
endif()


# Compatibility across IDF v5.x and v6.x
if(IDF_VERSION_MAJOR GREATER_EQUAL 6 OR (IDF_VERSION_MAJOR EQUAL 5 AND IDF_VERSION_MINOR GREATER_EQUAL 2))
    list(APPEND COMPONENT_REQUIRES esp_driver_gpio esp_driver_uart)
endif()

register_component()