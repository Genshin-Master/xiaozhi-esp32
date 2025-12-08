#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

#include "esp_err.h"

/**
 * @brief Pitch/Roll -> Servo ticks lookup table used as feedforward map for INT_Neck_Control.
 */
class NeckPoseLookupTable
{
public:
    struct GridAxis
    {
        int16_t min_deg = 0;
        uint8_t step_deg = 1;
        uint8_t count = 0;
    };

    struct Entry
    {
        uint16_t servo2_ticks = 0;
        uint16_t servo3_ticks = 0;
        uint16_t flags = 0; // bit0 = valid sample
    };

    struct QueryResult
    {
        uint16_t servo2_ticks = 0;
        uint16_t servo3_ticks = 0;
    };

    struct Header
    {
        uint32_t magic = 0x424b544e; // 'NKTB'
        uint16_t version = 0x0001;
        uint16_t header_len = 32;
        GridAxis pitch;
        GridAxis roll;
        uint8_t reserved[12] = {0}; // 保留
        uint32_t table_crc32 = 0;
    };

public:
    NeckPoseLookupTable();

    bool isLoaded() const { return loaded_; }

    const GridAxis &pitchAxis() const { return pitch_axis_; }
    const GridAxis &rollAxis() const { return roll_axis_; }

    /**
     * @brief Attempt to load lookup table from binary file.
     */
    esp_err_t loadFromFile(const char *path);

    /**
     * @brief Save current table content to binary file.
     * @note Intended for calibration task. Returns ESP_ERR_INVALID_STATE if table is empty.
     */
    esp_err_t saveToFile(const char *path) const;

    /**
     * @brief Clear loaded data and mark table as unavailable.
     */
    void clear();

    /**
     * @brief Query feedforward servo ticks with bilinear interpolation.
     * @return true if lookup succeeded with valid data for the surrounding nodes.
     */
    bool interpolate(float pitch_deg, float roll_deg, QueryResult &out) const;

    /**
     * @brief Mutable access for calibration code to fill entries.
     */
    Entry *mutableEntry(size_t pitch_index, size_t roll_index);

    size_t entryCount() const { return entries_.size(); }

    void configureGrid(const GridAxis &pitch, const GridAxis &roll);

private:
    bool validateHeader(const Header &header) const;
    size_t index(size_t pitch_index, size_t roll_index) const;
    float clamp(float value, float lo, float hi) const;
    void updateBounds();

private:
    GridAxis pitch_axis_{};
    GridAxis roll_axis_{};
    std::vector<Entry> entries_;
    bool loaded_ = false;
    float pitch_min_ = 0.0f;
    float pitch_max_ = 0.0f;
    float roll_min_ = 0.0f;
    float roll_max_ = 0.0f;
};
