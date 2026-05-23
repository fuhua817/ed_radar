cmake_minimum_required(VERSION 3.16)

set(COMPONENT_REQUIRES 
        nvs_flash
        driver
        ed_common
        ed_software_serial
        ed_log
)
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

register_component()