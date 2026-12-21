#include "BatteryMonitor.h"

using namespace Adafruit_LittleFS_Namespace;

BatteryMonitor::BatteryMonitor(const Config& cfg, INA226& ina, FILESYSTEM& fs, MicrosFn micros)
    : cfg_(cfg), ina_(ina),
      fs_(fs),    
      micros_(micros), 
      soc_mAh_(0), mAh_since_full_(0),
      last_voltage_(0), last_current_mA_(0),
      temp_current_mA_(0), charged_mAh_(0),
      last_idle_sample_us_(0), last_non_resting_us_(0),
      full_condition_start_us_(0), full_condition_active_(false),
      empty_condition_start_us_(0), empty_condition_active_(false),
      last_persist_us_(0),
      tx_start_us_(0), tx_current_sum_mA_(0), tx_sample_count_(0)
{}

bool BatteryMonitor::begin() {
  if (!ina_.begin()) return false;
  Serial.println(F("INA226 begin succeeded..."));
  if (!ina_.isConnected()) return false;
  Serial.println(F("INA226 is connected..."));

  // Configures the internal calibration register for you.
  // VERIFY: return value / error enum names against your installed
  // library version (library has changed its error codes across
  // releases — check INA226.h for the current enum, e.g.
  // INA226_ERR_NONE / similar, and confirm 0 == success).
  Serial.println("INA226: setting shunt value... ");
    Serial.print(cfg_.max_expected_current_A, 3); // Prints 3 decimal places
    Serial.print("; ");
    Serial.println(cfg_.shunt_ohms, 3);          // Prints 3 decimal places + newline

  int rv = ina_.setMaxCurrentShunt(cfg_.max_expected_current_A, cfg_.shunt_ohms);
  if (rv != 0) {
    // Common causes: shunt value too low/high for the current range,
    // or max current unreachable given shunt value & ADC range.
    Serial.println(("INA226 SHUNT ERROR !!!: "));
    Serial.print(rv);
    return false;
  }
  
  startMeasurementIdle();
  
  while (!pollResultIdle() && (millis() - trigger_ms_) < 300) {
    delay(5);
  }

  if (!restore()) {
    float guess_pct = ocvToSoC(last_voltage_);
    soc_mAh_ = (guess_pct / 100.0f) * cfg_.capacity_mAh;

    Serial.println(F("Warning: No file found... creating new one..."));
    persist();
  }

  uint32_t now = micros_();
  last_idle_sample_us_ = now;
  last_non_resting_us_ = now;
  last_persist_us_ = now;
  return true;
}

void BatteryMonitor::setNormalMode() {
    // AVG=64, VBUSCT/VSHCT=1.1ms — smooth idle reads, low I2C/ADC overhead.
    // VERIFY: exact constant names in your library version's header —
    // these are commonly named like below, but check INA226.h.
    ina_.setAverage(INA226_64_SAMPLES);
    ina_.setBusVoltageConversionTime(INA226_1100_us);
    ina_.setShuntVoltageConversionTime(INA226_1100_us);
}

void BatteryMonitor::setFastMode() {
    // AVG=1, fastest conversion time — for capturing TX current bursts
    // with minimal smoothing/latency.
    ina_.setAverage(INA226_1_SAMPLE);
    ina_.setBusVoltageConversionTime(INA226_140_us);
    ina_.setShuntVoltageConversionTime(INA226_140_us);
}

void BatteryMonitor::startMeasurementIdle() {
    if (!measuringIdle_) {
        startedMeasuringIdle_ = false;
        measuringIdle_ = true;        
    }        
}
void BatteryMonitor::startMeasurementOnTx() {
    if (!measuringOnTx_) {
        startedMeasuringOnTx_ = false;
        measuringOnTx_ = true;
        measurementOnTxEnded_ = false;
    }        
}

void BatteryMonitor::stopMeasurementOnTx() {
    measuringOnTx_ = false;
    startedMeasuringOnTx_ = false;
    measurementOnTxEnded_ = true;
}

bool BatteryMonitor::pollResultIdle() {
    if (!measuringIdle_) return false;

    if(!startedMeasuringIdle_)
    {
        setNormalMode();

        ina_.setModeShuntBusTrigger();
        trigger_ms_ = millis();

        startedMeasuringIdle_ = true;
    }

    if (ina_.isConversionReady()) {
        float voltage_V  = ina_.getBusVoltage();
        float current_mA = ina_.getCurrent_mA();
        ina_.shutDown();

        updateIdle(voltage_V, current_mA);

        measuringIdle_ = false; 
        startedMeasuringIdle_ = false;           
        return true;
    }

    // Safety timeout in case of bus glitch
    if (millis() - trigger_ms_ > 300) {
        ina_.shutDown();           
        measuringIdle_ = false;      
        startedMeasuringIdle_ = false;          
    }       
        
    return false;
}

bool BatteryMonitor::pollResultOnTx() {
    if (!measuringOnTx_) return false;
    
    if(!startedMeasuringOnTx_){
        setFastMode();
        tx_start_us_ = micros_();
        tx_current_sum_mA_ = 0.0f;
        tx_sample_count_ = 0;

        ina_.setModeShuntBusTrigger();
        trigger_ms_ = millis(); 

        startedMeasuringOnTx_ = true;
    }        

    if (ina_.isConversionReady()) {
        float voltage_V  = ina_.getBusVoltage();
        float current_mA = ina_.getCurrent_mA();  

        last_current_mA_ = current_mA;
        
        tx_current_sum_mA_ += current_mA;
        last_voltage_ = voltage_V;
        tx_sample_count_++;

        ina_.setModeShuntBusTrigger();
        return true;
    }      
    
    ina_.setModeShuntBusTrigger();
    return false;
}


// ---------------- Updating battery info ----------------

void BatteryMonitor::updateIdle(float voltage_V, float current_mA) {
    uint32_t now = micros_();
    float dt_h = (now - last_idle_sample_us_) / 3600.0e6f;
    last_idle_sample_us_ = now;

    last_voltage_ = voltage_V;
    last_current_mA_ = current_mA;
    temp_current_mA_ = current_mA;

    //Just to reset at max battery level and min
    // float guessSoC = ocvToSoC(last_voltage_);
    // if(guessSoC == LIFEPO4_OCV_TABLE[0].soc_pct)
    // {
    //     soc_mAh_ = cfg_.capacity_mAh;
    //     return;
    // }
    // else if(guessSoC == LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE_LEN - 1].soc_pct)
    // {
    //     soc_mAh_ = 0;
    //     return;
    // }

    applyCoulombDelta(current_mA, dt_h);

    bool resting = fabsf(current_mA) < cfg_.rest_current_threshold_mA;
    if (!resting) last_non_resting_us_ = now;

    checkResync(resting);

    // Gentle long-timescale voltage correction, only meaningful at rest.
    if (resting && (now - last_non_resting_us_) > 0) {
        applyOcvComplementaryFilter(voltage_V);
    }
}

void BatteryMonitor::updateOnTxEnd()
{    
    if(measurementOnTxEnded_)
    {
        measuringOnTx_ = false;
        startedMeasuringOnTx_ = false;
        ina_.shutDown();  

        uint32_t now = micros_();
        uint32_t duration_us = now - tx_start_us_;

        float avg_current_mA = (tx_sample_count_ > 0)
            ? (tx_current_sum_mA_ / tx_sample_count_)
            : last_current_mA_; // fallback if no samples captured

        float dt_h = duration_us / 3600.0e6f;
        applyCoulombDelta(avg_current_mA, dt_h);

        last_current_mA_ = temp_current_mA_;    
        last_idle_sample_us_ = now; // avoid double-counting this window in updateIdle()

        measurementOnTxEnded_ = false;
    }    
}

// ---------------- Core coulomb counting ----------------

void BatteryMonitor::applyCoulombDelta(float current_mA, float dt_hours) {
    if (current_mA > 0.0f) {
        // Charging
        float charge_in_mAh = current_mA * dt_hours * cfg_.charge_efficiency;
        soc_mAh_ += charge_in_mAh;
        charged_mAh_ += charge_in_mAh;
    } else {
        // Discharging
        float charge_out_mAh = current_mA * dt_hours;
        soc_mAh_ += charge_out_mAh;
        mAh_since_full_ -= charge_out_mAh;
    }

    if (soc_mAh_ > cfg_.capacity_mAh) soc_mAh_ = cfg_.capacity_mAh;
    if (soc_mAh_ < 0.0f) soc_mAh_ = 0.0f;
}

// ---------------- Hard resync at full/empty knees ----------------

void BatteryMonitor::checkResync(bool resting) {
    uint32_t now = micros_();
    bool charging = last_current_mA_ < -5.0f;

    // Full-charge confirmation: CV phase tapering off near full voltage.
    if (charging &&
        last_voltage_ >= cfg_.full_voltage_threshold &&
        fabsf(last_current_mA_) <= cfg_.taper_current_mA) {

        if (!full_condition_active_) {
            full_condition_active_ = true;
            full_condition_start_us_ = now;
        } else if ((now - full_condition_start_us_) >= cfg_.full_confirm_time_s * 1000000UL) {
            soc_mAh_ = cfg_.capacity_mAh;
            mAh_since_full_ = 0.0f;
            charged_mAh_ = 0.0f;
            full_condition_active_ = false;
        }
    } else {
        full_condition_active_ = false;
    }

    // Empty confirmation: must be resting (not under charge/discharge load)
    // so the voltage reading approximates true OCV, not an IR-drop artifact.
    if (resting && last_voltage_ <= cfg_.empty_voltage_threshold) {
        if (!empty_condition_active_) {
            empty_condition_active_ = true;
            empty_condition_start_us_ = now;
        } else if ((now - empty_condition_start_us_) >= cfg_.empty_confirm_time_s * 1000000UL) {

            if (cfg_.enable_capacity_learning &&
                mAh_since_full_ > cfg_.capacity_mAh * 0.5f &&   // sanity bound
                mAh_since_full_ < cfg_.capacity_mAh * 1.2f) {
                float learned = mAh_since_full_;
                float new_cap = cfg_.capacity_mAh * (1.0f - cfg_.capacity_learn_rate)
                               + learned * cfg_.capacity_learn_rate;
                // Clamp against implausible single-cycle outliers
                float nameplate_floor = cfg_.capacity_mAh * 0.5f;
                float nameplate_ceil  = cfg_.capacity_mAh * 1.1f;
                if (new_cap < nameplate_floor) new_cap = nameplate_floor;
                if (new_cap > nameplate_ceil)  new_cap = nameplate_ceil;
                cfg_.capacity_mAh = new_cap;
            }

            soc_mAh_ = 0.0f;
            empty_condition_active_ = false;
        }
    } else {
        empty_condition_active_ = false;
    }
}

// ---------------- Long-timescale voltage complementary filter ----------------
// This does NOT replace coulomb counting — it slowly pulls the running
// total toward the voltage-implied estimate to bound long-term drift,
// weighted by how trustworthy the voltage reading is at this point on
// the curve (steep near empty/full = trustworthy, flat mid-range = not).

float BatteryMonitor::ocvToSoC(float voltage) const {
    if (voltage >= LIFEPO4_OCV_TABLE[0].voltage) return LIFEPO4_OCV_TABLE[0].soc_pct;
    if (voltage <= LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE_LEN - 1].voltage)
        return LIFEPO4_OCV_TABLE[LIFEPO4_OCV_TABLE_LEN - 1].soc_pct;

    for (int i = 0; i < LIFEPO4_OCV_TABLE_LEN - 1; i++) {
        float v_hi = LIFEPO4_OCV_TABLE[i].voltage;
        float v_lo = LIFEPO4_OCV_TABLE[i + 1].voltage;
        if (voltage <= v_hi && voltage >= v_lo) {
            float frac = (v_hi > v_lo) ? (voltage - v_lo) / (v_hi - v_lo) : 0.0f;
            return LIFEPO4_OCV_TABLE[i + 1].soc_pct +
                   frac * (LIFEPO4_OCV_TABLE[i].soc_pct - LIFEPO4_OCV_TABLE[i + 1].soc_pct);
        }
    }
    return 50.0f;
}

float BatteryMonitor::ocvConfidence(float voltage) const {
    const float MAX_SLOPE = 0.025f; // V per %SoC — tune to your table's steepest segment
    for (int i = 0; i < LIFEPO4_OCV_TABLE_LEN - 1; i++) {
        float v_hi = LIFEPO4_OCV_TABLE[i].voltage;
        float v_lo = LIFEPO4_OCV_TABLE[i + 1].voltage;
        if (voltage <= v_hi && voltage >= v_lo) {
            float dV = v_hi - v_lo;
            float dSoC = LIFEPO4_OCV_TABLE[i].soc_pct - LIFEPO4_OCV_TABLE[i + 1].soc_pct;
            if (dSoC <= 0.0f) return 0.05f;
            float slope = dV / dSoC;
            float conf = slope / MAX_SLOPE;
            if (conf > 1.0f) conf = 1.0f;
            if (conf < 0.05f) conf = 0.05f; // floor: even flat region gets a tiny pull
            return conf;
        }
    }
    return 0.05f;
}

void BatteryMonitor::applyOcvComplementaryFilter(float voltage) {
    const float MAX_BLEND_GAIN = 0.02f; // at most 2% pull toward voltage estimate per call
    float confidence = ocvConfidence(voltage);
    float gain = confidence * MAX_BLEND_GAIN;

    float ocv_soc_pct = ocvToSoC(voltage);
    float ocv_mAh = (ocv_soc_pct / 100.0f) * cfg_.capacity_mAh;

    soc_mAh_ += gain * (ocv_mAh - soc_mAh_);      
}

// ---------------- Reporting ----------------

float BatteryMonitor::getSoCPercent() const {
    if (cfg_.capacity_mAh <= 0.0f) return 0.0f;
    return (soc_mAh_ / cfg_.capacity_mAh) * 100.0f;
}

float BatteryMonitor::getState() const {
    if (last_voltage_ <= cfg_.critical_voltage) return 0.0f;   //BatteryState::CRITICAL;
    if (last_voltage_ <= cfg_.low_batt_voltage) return 1.0f;   //BatteryState::LOW_LEVEL;
    if (last_current_mA_ > 5.0f) return 2.0f;                  //BatteryState::CHARGING;
    if (fabsf(last_current_mA_) < cfg_.rest_current_threshold_mA) return 3.0f; //BatteryState::IDLE_RESTING;
    return 4.0f;                                               //BatteryState::DISCHARGING;
}
float BatteryMonitor::getTxState() const {
    if(measuringOnTx_) return 1.0f;
    else return 0;
}

// ---------------- Persistence ----------------

void BatteryMonitor::periodicMaintenance() {
    uint32_t now = micros_();
    // Persist every ~10 min — frequent enough to survive a reset without
    // much loss, infrequent enough to not wear flash on a long-lived node.
    if ((now - last_persist_us_) >= 600UL * 1000000UL) {
        persist();
        last_persist_us_ = now;
    }
}

void BatteryMonitor::persist() {
    PersistState st;
    memset(&st, 0, sizeof(PersistState));

    st.magic = PERSIST_MAGIC;
    st.soc_mAh = soc_mAh_;
    st.capacity_mAh = cfg_.capacity_mAh; 
    st.crc = crc16(reinterpret_cast<const uint8_t*>(&st), 12); 

    // WRITE DATA TO FLASH
    // Atidarome failą įrašymui (senas turinys bus ištrintas)
    fs_.remove(cfg_.stateFilePath);

    File file = fs_.open(cfg_.stateFilePath, FILE_O_WRITE);
    if (!file) {
        Serial.println("ERROR!: Can not open file...");        
    }
    
    // Įrašome visą struktūrą kaip baitų masyvą
    size_t written = file.write(reinterpret_cast<const uint8_t*>(&st), sizeof(PersistState));
    file.close(); // Svarbu: uždarymas garantuoja duomenų išsaugojimą Flash
    if (written != sizeof(PersistState)) {
        Serial.println("ERROR!: wrong write byte count...");        
    }
}

bool BatteryMonitor::restore() {
    PersistState st;    
    memset(&st, 0, sizeof(PersistState));

    File file = fs_.open(cfg_.stateFilePath, FILE_O_READ);
    if (!file) {
        Serial.println("Error: file corupted!");
        return false;
    }

    // Nuskaitome baitus tiesiai į struktūros atmintį
    size_t readBytes = file.read(reinterpret_cast<uint8_t*>(&st), sizeof(PersistState));
    file.close();

    if (readBytes != sizeof(PersistState)) {
        Serial.println("ERROR!: wrong read byte count...");
        return false;
    }

    // Validacija 1: Tikriname Magic Number
    if (st.magic != PERSIST_MAGIC) {
        Serial.println("ERROR!: wrong magic number...");
        return false;
    }
    
    uint16_t crc = crc16(reinterpret_cast<const uint8_t*>(&st), 12); 
    if (crc != st.crc)
    {
        Serial.println("ERROR!: CRC error...");
        return false;
    } 
    soc_mAh_ = st.soc_mAh;
    if (st.capacity_mAh > 0.0f) cfg_.capacity_mAh = st.capacity_mAh;
    return true;
}

uint16_t BatteryMonitor::crc16(const uint8_t* data, size_t len) const {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}