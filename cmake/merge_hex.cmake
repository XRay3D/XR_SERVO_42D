# Склейка файлов Intel HEX: записи данных всех входов, одна запись конца файла.
# cmake -DOUT=… -DIN1=… -DIN2=… -P merge_hex.cmake. Области входов не должны пересекаться
# (загрузчик — до 0x08002000, прошивка — после).
set(result "")
foreach(f ${IN1} ${IN2})
    file(STRINGS ${f} lines NO_HEX_CONVERSION) # иначе CMake сам переводит HEX в двоичный вид
    foreach(l ${lines})
        string(LENGTH "${l}" n)
        if(n LESS 11)
            continue()
        endif()
        string(SUBSTRING "${l}" 7 2 type)
        if(NOT type STREQUAL "01" AND NOT type STREQUAL "05") # конец файла и точка входа
            string(APPEND result "${l}\n")
        endif()
    endforeach()
endforeach()
string(APPEND result ":00000001FF\n")
file(WRITE ${OUT} "${result}")
