#!/usr/bin/env python3
"""Adds MPU6050 init debug reporting to Core/Src/app.c.

Run from the project root (the folder with the Makefile):
    python apply_debug_patch.py

Makes a backup at Core/Src/app.c.bak first. Safe to re-run: it refuses to
patch twice.
"""
import re
import shutil
import sys

PATH = "Core/Src/app.c"

with open(PATH) as f:
    src = f.read()

if "dbg_who" in src:
    sys.exit("Already patched (found dbg_who). Nothing to do.")

shutil.copy(PATH, PATH + ".bak")

# 1) debug variables just above mpu_init()
decl = "static uint8_t mpu_init(void)"
if decl not in src:
    sys.exit("Could not find mpu_init() declaration. Patch NOT applied.")
src = src.replace(
    decl,
    "static volatile uint8_t dbg_who, dbg_st;   /* DEBUG: MPU6050 init result */\n" + decl,
    1,
)

# 2) record the WHO_AM_I read result
old_read = ("if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x75, I2C_MEMADD_SIZE_8BIT, &who, 1, 50) "
            "!= HAL_OK) return 0;")
new_read = ("HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x75, "
            "I2C_MEMADD_SIZE_8BIT, &who, 1, 50);\n"
            "  dbg_st = (uint8_t)st; dbg_who = who;\n"
            "  if (st != HAL_OK) return 0;")
if old_read not in src:
    sys.exit("Could not find the WHO_AM_I read line. Patch NOT applied.")
src = src.replace(old_read, new_read, 1)

# 3) report the result every 500 ms while the sensor is not OK
loop_re = re.compile(r"(void\s+app_loop\s*\(\s*void\s*\)\s*\{)")
if not loop_re.search(src):
    sys.exit("Could not find app_loop(). Patch NOT applied.")
debug_block = r"""\1
  /* DEBUG: report MPU6050 init result via the status frame */
  static uint32_t dbg_t;
  if (!sensor_ok && (HAL_GetTick() - dbg_t) > 500) {
    dbg_t = HAL_GetTick();
    uint8_t dd[8] = {0};
    dd[0] = 1 << 4;              /* SENSOR-FAULT flag */
    put16(&dd[2], dbg_who);      /* shows as "tach" in monitor.py */
    put16(&dd[4], dbg_st);       /* shows as "miss" in monitor.py */
    send_frame(0x01FF, dd);
  }
"""
src = loop_re.sub(debug_block, src, count=1)

with open(PATH, "w") as f:
    f.write(src)

print("Patched", PATH, "(backup in", PATH + ".bak)")
