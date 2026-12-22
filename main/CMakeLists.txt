# kscreen brings LVGL with it (main/idf_component.yml).
idf_component_register(
    SRCS "app_main.c" "dice_ao.c" "dice.c" "rattle.c" "sound.c" "die3d.c" "motion.c" "redraw.c"
    INCLUDE_DIRS "."
    REQUIRES kode
    PRIV_REQUIRES kscreen esp_timer
)
