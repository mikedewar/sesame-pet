

set(srcs "main.c"
)
set(INCLUDE_DIRS 
    "."
)

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS ${INCLUDE_DIRS})
