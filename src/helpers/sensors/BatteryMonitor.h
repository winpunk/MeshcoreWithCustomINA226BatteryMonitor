#pragma once
#include <INA226.h>
#include <cstdint>
#include <cmath>
#include <Arduino.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

#define FILESYSTEM  InternalFileSystem

// ---------------------------------------------------------------------
// LiFePO4 resting open-circuit-voltage table (1S cell, ~25°C, settled).
// This curve is CELL-SPECIFIC — these are typical/approximate values.
// For best accuracy, characterize YOUR cell: fully charge, rest 2+ hours,
// then discharge in small steps with long rests, logging resting voltage
// vs. remaining capacity. Replace this table with your measured data.
// ---------------------------------------------------------------------
struct OcvPoint { float soc_pct; float voltage; };

static const OcvPoint LIFEPO4_OCV_TABLE[] = {
    {100.0f, 3.40f},
    { 90.0f, 3.35f},
    { 80.0f, 3.32f},
    { 70.0f, 3.30f},
    { 60.0f, 3.28f},
    { 50.0f, 3.26f},
    { 40.0f, 3.24f},
    { 30.0f, 3.20f},
    { 20.0f, 3.15f},
    { 10.0f, 3.00f},
    {  5.0f, 2.90f},
    {  0.0f, 2.50f},
};
static const int LIFEPO4_OCV_TABLE_LEN =
    sizeof(LIFEPO4_OCV_TABLE) / sizeof(LIFEPO4_OCV_TABLE[0]);

enum class BatteryState { CHARGING, DISCHARGING, IDLE_RESTING, LOW_LEVEL, CRITICAL };

class BatteryMonitor {
public:
    struct Config {
        float capacity_mAh;
        float shunt_ohms;
        float max_expected_current_A;
        float charge_efficiency;
        float full_voltage_threshold;
        float empty_voltage_threshold;
        float taper_current_mA;
        float rest_current_threshold_mA;
        uint32_t full_confirm_time_s;
        uint32_t empty_confirm_time_s;
        float low_batt_voltage;
        float critical_voltage;
        bool  enable_capacity_learning;
        float capacity_learn_rate;
        char* stateFilePath;
    };

    using MicrosFn     = uint32_t (*)();

    // Pass in an already-constructed INA226 instance (so you control the
    // I2C address / Wire bus from your main sketch).
    BatteryMonitor(const Config& cfg, INA226& ina, FILESYSTEM& fs, MicrosFn micros);

    bool begin();    
    void startMeasurementIdle();
    void startMeasurementOnTx();
    void stopMeasurementOnTx();    
    bool pollResultIdle();
    bool pollResultOnTx();
    void updateIdle(float voltage_V, float current_mA);
    void updateOnTxEnd();
    void periodicMaintenance();

    float getSoCPercent() const;
    float getTxState() const;
    float getSoC_mAh() const { return soc_mAh_; }    
    float getmAh_since_full() const { return mAh_since_full_; }
    float getmAh_charged() const { return charged_mAh_; }
    float getVoltage() const { return last_voltage_; }
    float getCurrentMA() const { return last_current_mA_; }
    float getLearnedCapacity_mAh() const { return cfg_.capacity_mAh; }
    float getState() const;
    bool isLowBattery() const { return last_voltage_ <= cfg_.low_batt_voltage; }
    bool isCritical() const { return last_voltage_ <= cfg_.critical_voltage; }

private:
    struct PersistState {
        uint32_t magic;
        float soc_mAh;
        float capacity_mAh;
        uint16_t crc;
    };
    static const uint32_t PERSIST_MAGIC = 0xBA77E519;

    Config cfg_;
    INA226& ina_;
    FILESYSTEM& fs_;
    MicrosFn micros_;
    void* halCtx_;       
    
    bool measuringIdle_;
    bool startedMeasuringIdle_;
    bool measuringOnTx_;
    bool startedMeasuringOnTx_;
    bool measurementOnTxEnded_;
    uint32_t trigger_ms_ = 0;

    float soc_mAh_;
    float mAh_since_full_;
    float last_voltage_;
    float last_current_mA_;
    float temp_current_mA_;
    float charged_mAh_;

    uint32_t last_idle_sample_us_;
    uint32_t last_non_resting_us_;
    uint32_t full_condition_start_us_;
    bool full_condition_active_;
    uint32_t empty_condition_start_us_;
    bool empty_condition_active_;
    uint32_t last_persist_us_;

    uint32_t tx_start_us_;
    float tx_current_sum_mA_;
    uint32_t tx_sample_count_;

    void setFastMode();
    void setNormalMode();

    void applyCoulombDelta(float current_mA, float dt_hours);
    void checkResync(bool resting);
    void applyOcvComplementaryFilter(float voltage);
    float ocvToSoC(float voltage) const;
    float ocvConfidence(float voltage) const;

    void persist();
    bool restore();
    uint16_t crc16(const uint8_t* data, size_t len) const;
};

extern BatteryMonitor batteryMonitor;