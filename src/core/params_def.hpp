// clang-format off
/*
 * Единая таблица параметров. Из неё строятся: массив значений, регистры Modbus
 * (адрес = порядковый номер), меню на экране, хранение во flash и документация.
 *
 * Новые параметры добавлять ТОЛЬКО В КОНЕЦ: порядок — это адреса Modbus и раскладка
 * сохранённого блока. При перестановке увеличить PARAMS_LAYOUT_VERSION в param_slot.hpp.
 *
 * X(ид, имя (до 11 символов, для экрана), мин, макс, умолч., единица, десятичных знаков,
 *   флаги, группа, варианты перечисления через '|' либо "")
 *
 * Все значения — беззнаковые 16-битные (один регистр Modbus).
 */
#pragma once
#define PARAM_LIST(X) \
    /* ---- мотор и токи ---- */ \
    X(P_I_MAX,      "I max",      100,  3000, 1600, "mA",   0, 0,         G_MOTOR, "") \
    X(P_I_CONT,     "I cont",     100,  3000, 1200, "mA",   0, 0,         G_MOTOR, "") \
    X(P_I2T_TAU,    "I2t time",   1,    600,  20,   "s",    0, 0,         G_MOTOR, "") \
    X(P_I_OPEN,     "I open",     100,  2500, 1000, "mA",   0, 0,         G_MOTOR, "") \
    X(P_POLE_PAIRS, "Pole pairs", 1,    100,  50,   "",     0, PF_OFF,    G_MOTOR, "") \
    X(P_R_MOHM,     "R phase",    100,  30000, 2000, "mOhm", 0, PF_OFF,   G_MOTOR, "") \
    X(P_L_10UH,     "L phase",    10,   5000, 300,  "mH",   2, PF_OFF,    G_MOTOR, "") \
    X(P_CUR_BW,     "Cur BW",     100,  3000, 1000, "Hz",   0, 0,         G_MOTOR, "") \
    X(P_FW_IMAX,    "FW Imax",    0,    3000, 800,  "mA",   0, 0,         G_MOTOR, "") \
    X(P_FLUX,       "Flux",       0,    30000, 0,   "uWb",  0, 0,         G_MOTOR, "") \
    X(P_COG_AMP,    "Cog Amp",    0,    1000, 0,    "mA",   0, 0,         G_MOTOR, "") \
    X(P_COG_PH,     "Cog Phase",  0,    359,  0,    "deg",  0, 0,         G_MOTOR, "") \
    /* ---- контуры ---- */ \
    X(P_ACCEL_A,    "Accel/Amp",  20,   60000, 2500, "rps2/A", 0, 0,      G_LOOP,  "") \
    X(P_VEL_BW,     "Vel BW",     5,    500,  100,  "Hz",   0, 0,         G_LOOP,  "") \
    X(P_VEL_KI,     "Vel Ki",     0,    2000, 125,  "1/s",  0, 0,         G_LOOP,  "") \
    X(P_POS_KP,     "Pos Kp",     1,    2000, 150,  "1/s",  0, 0,         G_LOOP,  "") \
    X(P_VEL_FF,     "Vel FF",     0,    150,  100,  "%",    0, 0,         G_LOOP,  "") \
    X(P_ACC_FF,     "Acc FF",     0,    150,  100,  "%",    0, 0,         G_LOOP,  "") \
    X(P_OBS_BW,     "Obs BW",     20,   3000, 400,  "Hz",   0, 0,         G_LOOP,  "") \
    X(P_SMOOTH,     "Smooth",     0,    50,   10,   "ms",   1, PF_OFF,    G_LOOP,  "") \
    /* ---- вход STEP/DIR/EN ---- */ \
    X(P_STEPS_REV,  "Steps/rev",  100,  65535, 3200, "",    0, PF_OFF,    G_INPUT, "") \
    X(P_STEP_EDGE,  "Step edge",  0,    1,    0,    "",     0, PF_OFF,    G_INPUT, "Fall|Rise") \
    X(P_DIR_INV,    "Dir invert", 0,    1,    0,    "",     0, PF_OFF,    G_INPUT, "No|Yes") \
    X(P_EN_MODE,    "En mode",    0,    2,    1,    "",     0, 0,         G_INPUT, "Low|High|Always") \
    X(P_EN_CLR,     "En clr flt", 0,    1,    1,    "",     0, 0,         G_INPUT, "No|Yes") \
    X(P_STEP_FILT,  "Step filt",  0,    15,   2,    "",     0, PF_OFF,    G_INPUT, "") \
    X(P_OFF_MODE,   "Off mode",   0,    1,    0,    "",     0, 0,         G_INPUT, "Free|Brake") \
    /* ---- выход аварии ---- */ \
    X(P_OUT_FUNC,   "Out func",   0,    2,    0,    "",     0, 0,         G_OUTPUT, "Fault|Ready|InPos") \
    X(P_OUT_POL,    "Out level",  0,    1,    0,    "",     0, 0,         G_OUTPUT, "ActHi|ActLo") \
    X(P_INPOS_WIN,  "InPos win",  1,    3600, 20,   "deg",  2, 0,         G_OUTPUT, "") \
    /* ---- защиты ---- */ \
    X(P_ERR_LIMIT,  "Err limit",  0,    3600, 36,   "deg",  1, 0,         G_PROT,  "") \
    X(P_ERR_TIME,   "Err time",   0,    5000, 100,  "ms",   0, 0,         G_PROT,  "") \
    X(P_OV_LIMIT,   "OV limit",   100,  360,  350,  "V",    1, 0,         G_PROT,  "") \
    X(P_UV_LIMIT,   "UV limit",   60,   300,  90,   "V",    1, 0,         G_PROT,  "") \
    X(P_OC_TRIP,    "OC trip",    500,  4800, 4000, "mA",   0, 0,         G_PROT,  "") \
    X(P_TEMP_MAX,   "Temp max",   40,   125,  95,   "C",    0, 0,         G_PROT,  "") \
    X(P_REGEN_W,    "Regen max",  0,    500,  10,   "W",    1, 0,         G_PROT,  "") \
    /* ---- система ---- */ \
    X(P_MODE,       "Mode",       0,    1,    0,    "",     0, PF_OFF,    G_SYS,   "Servo|Open") \
    X(P_PWM_KHZ,    "PWM freq",   16,   32,   25,   "kHz",  0, PF_REBOOT, G_SYS,   "") \
    X(P_MB_ADDR,    "MB addr",    1,    247,  1,    "",     0, PF_REBOOT, G_SYS,   "") \
    X(P_MB_BAUD,    "MB baud",    0,    8,    4,    "",     0, PF_REBOOT, G_SYS,   "9600|19200|38400|57600|115200|230400|460800|921600|2000000") \
    X(P_MB_PARITY,  "MB parity",  0,    2,    0,    "",     0, PF_REBOOT, G_SYS,   "None|Even|Odd") \
    X(P_DISP_SLEEP, "Disp sleep", 0,    3600, 30,   "s",    0, 0,         G_SYS,   "") \
    X(P_BRIGHT,     "Bright",     0,    9,    4,    "",     0, 0,         G_SYS,   "10%|20%|30%|40%|50%|60%|70%|80%|90%|100%") \
    X(P_ROTATE,     "Rotate",     0,    1,    0,    "",     0, 0,         G_SYS,   "0|180") \
    /* ---- тестовый ход ---- */ \
    X(P_TEST_VEL,   "Test vel",   1,    3000, 60,   "rpm",  0, 0,         G_TEST,  "") \
    X(P_TEST_ACC,   "Test acc",   1,    5000, 50,   "rps2", 0, 0,         G_TEST,  "") \
    X(P_TEST_DIST,  "Test dist",  1,    30000, 100, "rev",  2, 0,         G_TEST,  "") \
    X(P_TEST_PAUSE, "Test pause", 0,    60000, 300, "s",    3, 0,         G_TEST,  "") \
    X(P_FLUX_LAG,   "Flux lag",   0,    450,  0,    "deg",  1, 0,         G_MOTOR, "") \
    X(P_FLUX_DLY,   "Flux delay", 0,    200,  0,    "us",   0, 0,         G_MOTOR, "")
