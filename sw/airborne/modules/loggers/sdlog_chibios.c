/*
 * Copyright (C) 2013-2015 Gautier Hattenberger, Alexandre Bustico
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, write to
 * the Free Software Foundation, 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/*
 * @file modules/loggers/sdlog_chibios.c
 * @brief sdlog process with battery monitoring
 *
 */

#include <ch.h>
#include <hal.h>
#include "modules/loggers/sdlog_chibios/sdLog.h"
#include "modules/loggers/sdlog_chibios/usbStorage.h"
#include "modules/loggers/sdlog_chibios/printf.h"
#include "modules/loggers/sdlog_chibios.h"
#include "modules/tlsf/tlsf_malloc.h"
#include "mcu_periph/adc.h"
#include "mcu.h"
#include "led.h"

// Delay before starting SD log
#ifndef SDLOG_START_DELAY
#if INS_EKF2_LOG_INPUTS
/* the EKF2 only starts once the log is open to log all its inputs, don't wait long */
#define SDLOG_START_DELAY 2
#else
#define SDLOG_START_DELAY 30
#endif
#endif
#if INS_EKF2_LOG_INPUTS && SDLOG_START_DELAY > 5
PRINT_CONFIG_MSG("INS_EKF2_LOG_INPUTS: the EKF2 only starts after the SD log is open (SDLOG_START_DELAY), set it low")
#endif

// Auto-flush period (in seconds)
#ifndef SDLOG_AUTO_FLUSH_PERIOD
#define SDLOG_AUTO_FLUSH_PERIOD 10
#endif

// Contiguous storage memory (in Mo)
#ifndef SDLOG_CONTIGUOUS_STORAGE_MEM
#define SDLOG_CONTIGUOUS_STORAGE_MEM 50
#endif

/** Free space (in MB) to keep on the sd card for the new logs: the oldest logs are removed at start until it is reached.
 * 0 disables the removal */
#ifndef SDLOG_MIN_FREE_SPACE
#define SDLOG_MIN_FREE_SPACE 1024
#endif

// Flush file on power loss
#ifndef SDLOG_ENABLE_LOWBAT_FLUSH
#define SDLOG_ENABLE_LOWBAT_FLUSH TRUE
#endif


#if (!defined USE_ADC_WATCHDOG) || (USE_ADC_WATCHDOG == 0)
#error sdlog_chibios need USE_ADC_WATCHDOG in order to properly close files when power is unplugged
#endif

static const char PPRZ_LOG_NAME[] = "pprzlog_";
static const char PPRZ_LOG_DIR[] = "PPRZ";

/** Write the configuration of the firmware next to the logs (PPRZ/<md5>_<aircraft>.conf.gz),
 * so sd2log can decode them without the var/conf of the computer that built the firmware */
#ifndef SDLOG_CONF
#define SDLOG_CONF TRUE
#endif
#if SDLOG_CONF
#include "generated/aircraft_conf.h"
#endif
/** Result of writing the configuration, reported to the GCS */
static volatile SdioError sdlog_conf_error = SDLOG_OK;
// Error of the start step that failed, the storage status can be changed later by other calls
static volatile SdioError sdlog_start_error = SDLOG_OK;
static const char *sdlog_start_step = "";
static volatile uint8_t sdlog_start_fatfs = 0;
// Every switch into error is counted with its cause by the logger thread (it checks every second),
// so the GCS report (every LOGGER_STATUS) misses none and gives the cause of that moment
static volatile uint32_t sdlog_error_events = 0;
static volatile SdioError sdlog_error_cause = SDLOG_OK;
// Old logs removed at start to keep free space (pprz logs and flight recorder logs)
static SdLogRemoved sdlog_removed_logs = { 0 };
static SdLogRemoved sdlog_removed_fr_logs = { 0 };

/*
 * Start log thread
 */
static IN_DMA_SECTION(THD_WORKING_AREA(wa_thd_startlog, 4096));
static __attribute__((noreturn)) void thd_startlog(void *arg);

bool sdOk = false;

FileDes pprzLogFile = -1;

struct chibios_sdlog chibios_sdlog;

#if FLIGHTRECORDER_SDLOG
static const char FLIGHTRECORDER_LOG_NAME[] = "fr_";
static const char FR_LOG_DIR[] = "FLIGHT_RECORDER";
FileDes flightRecorderLogFile = -1;
#endif

/** sdlog status
 */
static enum {
  SDLOG_STOPPED = 0,
  SDLOG_RUNNING,
  SDLOG_ERROR
} chibios_sdlog_status;

/** sdlog filenames
 */
static char chibios_sdlog_filenames[68];
static char NO_FILE_NAME[] = "none";

#if PREFLIGHT_CHECKS
/* Preflight checks */
#include "modules/checks/preflight_checks.h"
static struct preflight_check_t sdlog_pfc;

static void sdlog_preflight(struct preflight_result_t *result) {
  if(chibios_sdlog_status != SDLOG_RUNNING) {
    const char *cause = (chibios_sdlog_status == SDLOG_STOPPED) ? "not started yet" :
                        sdlog_error_string(sdlog_start_error != SDLOG_OK ? sdlog_start_error : sdLogGetStorageStatus());
#ifdef SDLOG_PREFLIGHT_ERROR
    preflight_error(result, "SD log not running: %s", cause);
#else
    preflight_warning(result, "SD log not running: %s", cause);
#endif
  } else {
    preflight_success(result, "SDLogger running");
  }
}
#endif // PREFLIGHT_CHECKS

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"
/**
 * Tell the GCS in words why the logger does not run (no SD card, card full, ...): at the start and
 * every time it goes into error later, and when the configuration could not be written. A normal
 * start is not reported. Sent with the LOGGER_STATUS message, from the main thread.
 */
static void sdlog_report_status(struct transport_tx *trans, struct link_device *dev)
{
  static uint32_t reported_errors = 0;
  static bool start_reported = false;
  char msg[120];
  const uint32_t errors = sdlog_error_events;
  if (errors != reported_errors) {
    // went into error (at the start or later) since the last report
    reported_errors = errors;
    const SdioError start_error = sdlog_start_error;
    if (start_error != SDLOG_OK && sdlog_start_fatfs != 0) {
      // the start failed: the failing step and its FatFS result tell why the card could not be used
      chsnprintf(msg, sizeof(msg), "SD log error: %s (%s, FatFS %d)", sdlog_error_string(start_error),
                 sdlog_start_step, sdlog_start_fatfs);
    } else if (start_error != SDLOG_OK) {
      chsnprintf(msg, sizeof(msg), "SD log error: %s (%s)", sdlog_error_string(start_error), sdlog_start_step);
    } else {
      chsnprintf(msg, sizeof(msg), "SD log error: %s", sdlog_error_string(sdlog_error_cause));
    }
  } else if (!start_reported && chibios_sdlog_status != SDLOG_STOPPED) {
    // started: only removed old logs and a configuration that could not be written are reported,
    // a normal start is not
    start_reported = true;
    if (sdlog_conf_error != SDLOG_OK) {
      chsnprintf(msg, sizeof(msg), "SD log: configuration not written: %s", sdlog_error_string(sdlog_conf_error));
      pprz_msg_send_INFO_MSG(trans, dev, AC_ID, strlen(msg), msg);
    }
    if (sdlog_removed_logs.count == 0 && sdlog_removed_fr_logs.count == 0) {
      return;
    }
    // the numbers of the removed logs, so the user knows which flights are gone
    char pprz_range[24] = "";
    char fr_range[28] = "";
    if (sdlog_removed_logs.count > 0) {
      chsnprintf(pprz_range, sizeof(pprz_range), " %d-%d", (int)sdlog_removed_logs.first,
                 (int)sdlog_removed_logs.last);
    }
    if (sdlog_removed_fr_logs.count > 0) {
      chsnprintf(fr_range, sizeof(fr_range), " flight recorder %d-%d", (int)sdlog_removed_fr_logs.first,
                 (int)sdlog_removed_fr_logs.last);
    }
    chsnprintf(msg, sizeof(msg), "SD log: removed %d old logs%s%s to keep free space",
               (int)(sdlog_removed_logs.count + sdlog_removed_fr_logs.count), pprz_range, fr_range);
  } else {
    return;
  }
  pprz_msg_send_INFO_MSG(trans, dev, AC_ID, strlen(msg), msg);
}

static void send_sdlog_status(struct transport_tx *trans, struct link_device *dev)
{
  sdlog_report_status(trans, dev);
  uint8_t status = (uint8_t) chibios_sdlog_status;
  uint8_t errno = (uint8_t) sdLogGetStorageStatus();
  uint32_t used = (uint32_t) sdLogGetNbBytesWrittenToStorage();
  uint8_t size = strlen(chibios_sdlog_filenames);
  char *filenames = chibios_sdlog_filenames;
  if (size == 0) {
    // when no file opened
    filenames = NO_FILE_NAME;
    size = strlen(filenames);
  }
  pprz_msg_send_LOGGER_STATUS(trans, dev, AC_ID, &status, &errno, &used, size, filenames);
}
#endif


// Functions for the generic device API
static int sdlog_check_free_space(struct chibios_sdlog *p __attribute__((unused)), long *fd, uint16_t len)
{
  SdLogBuffer *sdb;
  SdioError status = sdLogAllocSDB(&sdb, len);
  if (status != SDLOG_OK) {
    return 0;
  } else {
    *fd = (long) sdb;
    return 1;
  }
}

static void sdlog_transmit(struct chibios_sdlog *p __attribute__((unused)), long fd, uint8_t byte)
{
  SdLogBuffer *sdb = (SdLogBuffer *) fd;
  uint8_t *data = (uint8_t *) sdLogGetBufferFromSDB(sdb);
  *data = byte;
  sdLogSeekBufferFromSDB(sdb, 1);
}

static void sdlog_transmit_buffer(struct chibios_sdlog *p __attribute__((unused)), long fd, uint8_t *data, uint16_t len)
{
  SdLogBuffer *sdb = (SdLogBuffer *) fd;
  memcpy(sdLogGetBufferFromSDB(sdb), data, len);
  sdLogSeekBufferFromSDB(sdb, len);
}

static void sdlog_send(struct chibios_sdlog *p, long fd)
{
  SdLogBuffer *sdb = (SdLogBuffer *) fd;
  sdLogWriteSDB(*(p->file), sdb);
}

static int null_function(struct chibios_sdlog *p __attribute__((unused))) { return 0; }
static uint8_t null_byte_function(struct chibios_sdlog *p __attribute__((unused))) { return 0; }

void chibios_sdlog_init(struct chibios_sdlog *sdlog, FileDes *file)
{
  // Store file descriptor
  sdlog->file = file;
  // Configure generic device
  sdlog->device.periph = (void *)(sdlog);
  sdlog->device.check_free_space = (check_free_space_t) sdlog_check_free_space;
  sdlog->device.put_byte = (put_byte_t) sdlog_transmit;
  sdlog->device.put_buffer = (put_buffer_t) sdlog_transmit_buffer;
  sdlog->device.send_message = (send_message_t) sdlog_send;
  sdlog->device.char_available = (char_available_t) null_function; // write only
  sdlog->device.get_byte = (get_byte_t) null_byte_function; // write only

}

void sdlog_chibios_init(void)
{
  chibios_sdlog_status = SDLOG_STOPPED;
#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_LOGGER_STATUS, send_sdlog_status);
#endif

#if PREFLIGHT_CHECKS
  preflight_check_register(&sdlog_pfc, sdlog_preflight);
#endif

  // Start polling on USB
  usbStorageStartPolling();

  // Start log thread
  chThdCreateStatic(wa_thd_startlog, sizeof(wa_thd_startlog),
                    NORMALPRIO + 2, thd_startlog, NULL);
}


void sdlog_chibios_finish(const bool flush)
{
  if (pprzLogFile != -1) {
    // if a FF_FS_REENTRANT is true, we can umount fs without closing
    // file, fatfs lock will assure that umount is done after a write,
    // and umount will close all open files cleanly. Thats the fatest
    // way to umount cleanly filesystem.
    //
    // if FF_FS_REENTRANT is false,
    // we have to flush and close files before unmounting filesystem
#if FF_FS_REENTRANT == 0
    sdLogCloseAllLogs(flush);
#else
    (void) flush;
#endif

    sdLogFinish();
    pprzLogFile = -1;
#if FLIGHTRECORDER_SDLOG
    flightRecorderLogFile = -1;
#endif
  }
  chibios_sdlog_status = SDLOG_STOPPED;
}

#if defined(SDLOG_BAT_ADC) && defined(SDLOG_BAT_CHAN)
/*
 * Bat survey thread
 */
#if SDLOG_ENABLE_LOWBAT_FLUSH
static THD_WORKING_AREA(wa_thd_bat_survey, 1024);
static __attribute__((noreturn)) void thd_bat_survey(void *arg);
static void  powerOutageIsr(void);
event_source_t powerOutageSource;
event_listener_t powerOutageListener;

#define DefaultAdcOfVoltage(voltage) ((uint32_t) (voltage/(DefaultVoltageOfAdc(1))))
static const uint16_t V_ALERT = DefaultAdcOfVoltage(5.5f);


/*
  powerOutageIsr is called within a lock zone from an isr, so no lock/unlock is needed
*/
static void powerOutageIsr(void)
{
  chEvtBroadcastI(&powerOutageSource);
}

static void thd_bat_survey(void *arg)
{
  (void)arg;
  chRegSetThreadName("battery survey");
  chEvtRegister(&powerOutageSource, &powerOutageListener, 1);
  chThdSleepMilliseconds(2000);

  register_adc_watchdog(&SDLOG_BAT_ADC, SDLOG_BAT_CHAN, V_ALERT, &powerOutageIsr);

  chEvtWaitOne(EVENT_MASK(1));
  // Only try to energy save is it is really a problem and not powered through USB
  if (palReadPad(SDLOG_USB_VBUS_PORT, SDLOG_USB_VBUS_PIN) == PAL_LOW) {
    // disable all required periph to save energy and maximize chance to flush files
    // to mass storage and avoid infamous dirty bit on filesystem
    mcu_energy_save();
  }

  // in case of powerloss, we should go fast and avoid to flush ram buffer
  sdlog_chibios_finish(false);

  // Only put to deep sleep in case there is no power on the USB
  if (palReadPad(SDLOG_USB_VBUS_PORT, SDLOG_USB_VBUS_PIN) == PAL_LOW) {
    mcu_reboot(MCU_REBOOT_POWEROFF);
  }
  chThdExit(0);
  while (true); // never goes here, only to avoid compiler  warning: 'noreturn' function does return
}
#endif // SDLOG_ENABLE_LOWBAT_FLUSH
#endif

/** Keep why the start failed (the first failing step only) */
static void sdlog_start_failed(const char *step, SdioError err)
{
  if (sdOk) {
    sdlog_start_step = step;
    sdlog_start_fatfs = sdLogGetFatfsResult();
    sdlog_start_error = err;
    sdlog_error_cause = err;
  }
  sdOk = false;
}

static void thd_startlog(void *arg)
{
  (void) arg;
  chRegSetThreadName("start log");
  char tmpFilename[32];

  // Wait before starting the log if needed
  chThdSleepSeconds(SDLOG_START_DELAY);
  // Check if we are already in USB Storage mode
  if (usbStorageIsItRunning()) {
    chThdSleepSeconds(20000);  // stuck here for hours FIXME stop the thread ?
  }

  // Init sdlog struct
  chibios_sdlog_init(&chibios_sdlog, &pprzLogFile);

  // Check for init errors
  sdOk = true;

  SdioError err = sdLogInit(NULL);
  if (err != SDLOG_OK) {
    sdlog_start_failed("init", err);
  } else {
    removeEmptyLogs(PPRZ_LOG_DIR, PPRZ_LOG_NAME, 50);
#if SDLOG_MIN_FREE_SPACE > 0
    // remove the oldest logs to keep space for the new ones (pprz logs first, then the flight recorder),
    // at most half of the card is freed. When not enough can be freed, the logs are still opened with the space left
    if (removeOldLogs(PPRZ_LOG_DIR, PPRZ_LOG_NAME, SDLOG_MIN_FREE_SPACE * 1024, &sdlog_removed_logs) == SDLOG_FSFULL) {
#if FLIGHTRECORDER_SDLOG
      removeOldLogs(FR_LOG_DIR, FLIGHTRECORDER_LOG_NAME, SDLOG_MIN_FREE_SPACE * 1024, &sdlog_removed_fr_logs);
#endif
    }
#endif
    err = sdLogOpenLog(&pprzLogFile, PPRZ_LOG_DIR,
                       PPRZ_LOG_NAME, SDLOG_AUTO_FLUSH_PERIOD, LOG_APPEND_TAG_AT_CLOSE_DISABLED,
                       SDLOG_CONTIGUOUS_STORAGE_MEM, LOG_PREALLOCATION_DISABLED, tmpFilename, sizeof(tmpFilename));
    if (err != SDLOG_OK) {
      sdlog_start_failed("open log", err);
    }
    chsnprintf(chibios_sdlog_filenames, sizeof(chibios_sdlog_filenames), "%s", tmpFilename);
#if FLIGHTRECORDER_SDLOG
    removeEmptyLogs(FR_LOG_DIR, FLIGHTRECORDER_LOG_NAME, 50);
    err = sdLogOpenLog(&flightRecorderLogFile, FR_LOG_DIR, FLIGHTRECORDER_LOG_NAME,
                       SDLOG_AUTO_FLUSH_PERIOD, LOG_APPEND_TAG_AT_CLOSE_DISABLED,
                       SDLOG_CONTIGUOUS_STORAGE_MEM, LOG_PREALLOCATION_DISABLED, tmpFilename, sizeof(tmpFilename));
    if (err != SDLOG_OK) {
      sdlog_start_failed("open flight recorder", err);
    }
    chsnprintf(chibios_sdlog_filenames, sizeof(chibios_sdlog_filenames), "%s,%s", chibios_sdlog_filenames, tmpFilename);
#endif
#if SDLOG_CONF
    // once per configuration, a failure does not stop the logging
    sdlog_conf_error = sdLogWriteFile(PPRZ_LOG_DIR, AIRCRAFT_CONF_NAME, aircraft_conf_gz, sizeof(aircraft_conf_gz));
#endif
  }

  if (sdOk) {
#if defined(SDLOG_BAT_ADC) && defined(SDLOG_BAT_CHAN) && SDLOG_ENABLE_LOWBAT_FLUSH
    // Create Battery Survey Thread with event
    chEvtObjectInit(&powerOutageSource);
    chThdCreateStatic(wa_thd_bat_survey, sizeof(wa_thd_bat_survey),
                      NORMALPRIO + 2, thd_bat_survey, NULL);
#endif

    chibios_sdlog_status = SDLOG_RUNNING;
  } else {
    chibios_sdlog_status = SDLOG_ERROR;
    sdlog_error_events++;
  }

  bool in_error = !sdOk;
  while (true) {
#ifdef SDLOG_LED
    LED_TOGGLE(SDLOG_LED);
#endif
    // Blink faster if init has errors
    chThdSleepMilliseconds(sdOk == true ? 1000 : 200);
    const SdioError storage = sdLogGetStorageStatus();
    if (storage != SDLOG_OK) {
      if (!in_error) {
        // a new error: keep its cause for the report
        sdlog_error_cause = storage;
        sdlog_error_events++;
      }
      in_error = true;
      chibios_sdlog_status = SDLOG_ERROR;
      sdOk = false;
    } else {
      // running again: a later error is not the start error anymore
      in_error = false;
      sdlog_start_error = SDLOG_OK;
      chibios_sdlog_status = SDLOG_RUNNING;
      sdOk = true;
    }


  }
}


void logger_log_msg_up(uint8_t* buf) {
  uint8_t ac_id = pprzlink_get_DL_INFO_MSG_UP_ac_id(buf);
  if(ac_id != AC_ID && ac_id != 0xFF) {
    return;
  }
  uint8_t fd = pprzlink_get_DL_INFO_MSG_UP_fd(buf);
  if(pprzLogFile != -1 && (fd == DEST_INFO_MSG_ALL || fd == DEST_INFO_MSG_PPRZLOG)) {
    uint8_t len = pprzlink_get_INFO_MSG_UP_msg_length(buf);
    uint8_t* msg = (uint8_t*) pprzlink_get_DL_INFO_MSG_UP_msg(buf);
    sdLogWriteRaw(pprzLogFile, msg, len);
    sdLogWriteByte(pprzLogFile, '\n');
  }
}

