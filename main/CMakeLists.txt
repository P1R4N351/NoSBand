idf_component_register(SRCS "app_main.c" "ccsds/ccsds_tables.c" "ccsds/ccsds_phy.c"
                       INCLUDE_DIRS "." "ccsds"
                       REQUIRES esp_sdr sdr_os esp_timer heap freertos)

set_source_files_properties(ccsds/ccsds_tables.c ccsds/ccsds_phy.c
                            PROPERTIES COMPILE_OPTIONS "-O2;-Wall;-Wextra;-Werror")
set_source_files_properties(ccsds/ccsds_phy.c
                            PROPERTIES COMPILE_DEFINITIONS "CCSDS_RX_ONLY=1")
