function(poya_format_hex_bytes INPUT_PATH ARRAY_NAME SIZE_NAME OUT_CODE_VAR)
    if(NOT EXISTS "${INPUT_PATH}")
        message(FATAL_ERROR "Missing UI asset: ${INPUT_PATH}")
    endif()
    file(READ "${INPUT_PATH}" HEX_STR HEX)
    string(LENGTH "${HEX_STR}" HEX_LEN)
    math(EXPR BYTE_LEN "${HEX_LEN} / 2")

    set(LINES "")
    if(BYTE_LEN EQUAL 0)
        set(LINES "    0x00\n")
    else()
        set(OFFSET 0)
        set(CHUNK_HEX_LEN 64)
        while(OFFSET LESS HEX_LEN)
            math(EXPR REMAIN "${HEX_LEN} - ${OFFSET}")
            if(REMAIN GREATER CHUNK_HEX_LEN)
                set(TAKE ${CHUNK_HEX_LEN})
            else()
                set(TAKE ${REMAIN})
            endif()
            string(SUBSTRING "${HEX_STR}" ${OFFSET} ${TAKE} CHUNK)
            string(REGEX REPLACE "([0-9a-fA-F][0-9a-fA-F])" "0x\\1," FORMATTED "${CHUNK}")
            string(APPEND LINES "    ${FORMATTED}\n")
            math(EXPR OFFSET "${OFFSET} + ${TAKE}")
        endwhile()
    endif()

    set(BLOCK "inline constexpr std::size_t ${SIZE_NAME} = ${BYTE_LEN};\n")
    string(APPEND BLOCK "inline constexpr unsigned char ${ARRAY_NAME}[] = {\n${LINES}};\n")
    set(${OUT_CODE_VAR} "${BLOCK}" PARENT_SCOPE)
endfunction()

poya_format_hex_bytes("${INDEX_HTML}" "kIndexHtmlData" "kIndexHtmlSize" CODE_HTML)
poya_format_hex_bytes("${STYLE_CSS}" "kStyleCssData" "kStyleCssSize" CODE_CSS)
poya_format_hex_bytes("${APP_JS}" "kAppJsData" "kAppJsSize" CODE_JS)

get_filename_component(OUT_DIR "${OUT_FILE}" DIRECTORY)
file(MAKE_DIRECTORY "${OUT_DIR}")

file(WRITE "${OUT_FILE}" "#pragma once

#include <cstddef>
#include <string_view>

namespace poya::embedded_ui {

${CODE_HTML}
${CODE_CSS}
${CODE_JS}

inline std::string_view indexHtml() {
    return { reinterpret_cast<const char*>(kIndexHtmlData), kIndexHtmlSize };
}

inline std::string_view styleCss() {
    return { reinterpret_cast<const char*>(kStyleCssData), kStyleCssSize };
}

inline std::string_view appJs() {
    return { reinterpret_cast<const char*>(kAppJsData), kAppJsSize };
}

}
")
