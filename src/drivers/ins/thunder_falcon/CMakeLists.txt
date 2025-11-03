px4_add_module(
    MODULE drivers__ins__thunder_falcon
    MAIN thunder_falcon
    SRCS
        ThunderFalcon.cpp
    HDRS
        ThunderFalcon.hpp
        nav_protocol.h
    COMPILE_FLAGS
        -Wno-address-of-packed-member
)
