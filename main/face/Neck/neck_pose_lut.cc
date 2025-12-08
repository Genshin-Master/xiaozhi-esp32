#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/stat.h>
#ifndef _WIN32
#include <unistd.h>
#else
#include <direct.h>
#include <io.h>
#endif
#include <type_traits>

#include "neck_pose_lut.h"
#include "esp_crc.h"
#include "esp_log.h"

namespace
{
    constexpr const char *TAG = "NeckPoseLUT";
    constexpr uint32_t kMagic = 0x424b544e; // 'NKTB'
    constexpr uint16_t kVersion = 0x0001;
    constexpr uint16_t kHeaderLength = 32;

    bool FlushFileSync(FILE *fp)
    {
        if (!fp)
        {
            return false;
        }

        if (fflush(fp) != 0)
        {
            return false;
        }

#ifndef _WIN32
        int fd = fileno(fp);
        if (fd < 0)
        {
            return false;
        }
        return fsync(fd) == 0;
#else
        int fd = _fileno(fp);
        if (fd < 0)
        {
            return false;
        }
        return _commit(fd) == 0;
#endif
    }

    inline uint32_t ComputeCrc(const void *data, size_t bytes)
    {
        return esp_crc32_le(0, static_cast<const uint8_t *>(data), bytes);
    }

    bool EnsureDirectoryRecursive(const std::string &path)
    {
        if (path.empty() || path == "/" || path == ".")
        {
            return true;
        }

        struct stat st{};
        if (stat(path.c_str(), &st) == 0)
        {
            return S_ISDIR(st.st_mode);
        }

        size_t slash = std::string::npos;
#ifdef _WIN32
        slash = path.find_last_of("/\\");
#else
        slash = path.find_last_of('/');
#endif
        if (slash != std::string::npos)
        {
            if (!EnsureDirectoryRecursive(path.substr(0, slash)))
            {
                return false;
            }
        }

#ifdef _WIN32
        return _mkdir(path.c_str()) == 0 || errno == EEXIST;
#else
        return mkdir(path.c_str(), 0775) == 0 || errno == EEXIST;
#endif
    }

    inline bool EnsureDirectory(const char *path)
    {
        std::string dir(path);
#ifdef _WIN32
        size_t slash = dir.find_last_of("/\\");
#else
        size_t slash = dir.find_last_of('/');
#endif
        if (slash == std::string::npos)
        {
            return true;
        }
        dir.resize(slash);
        return EnsureDirectoryRecursive(dir);
    }
}

static_assert(sizeof(NeckPoseLookupTable::Header) == 32, "Unexpected LUT header size");
static_assert(sizeof(NeckPoseLookupTable::Entry) == 6, "Unexpected LUT entry size");

NeckPoseLookupTable::NeckPoseLookupTable()
{
    pitch_axis_.min_deg = -25;
    pitch_axis_.step_deg = 1;
    pitch_axis_.count = 51;
    roll_axis_.min_deg = -18;
    roll_axis_.step_deg = 1;
    roll_axis_.count = 37;
    updateBounds();
}

void NeckPoseLookupTable::clear()
{
    entries_.clear();
    loaded_ = false;
}

void NeckPoseLookupTable::configureGrid(const GridAxis &pitch, const GridAxis &roll)
{
    pitch_axis_ = pitch;
    roll_axis_ = roll;
    entries_.assign(static_cast<size_t>(pitch_axis_.count) * static_cast<size_t>(roll_axis_.count), Entry{});
    updateBounds();
}

size_t NeckPoseLookupTable::index(size_t pitch_index, size_t roll_index) const
{
    return pitch_index * static_cast<size_t>(roll_axis_.count) + roll_index;
}

float NeckPoseLookupTable::clamp(float value, float lo, float hi) const
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;
    return value;
}

NeckPoseLookupTable::Entry *NeckPoseLookupTable::mutableEntry(size_t pitch_index, size_t roll_index)
{
    if (entries_.empty())
    {
        return nullptr;
    }

    if (pitch_index >= pitch_axis_.count || roll_index >= roll_axis_.count)
    {
        return nullptr;
    }
    size_t idx = index(pitch_index, roll_index);
    if (idx >= entries_.size())
    {
        return nullptr;
    }
    return &entries_[idx];
}

bool NeckPoseLookupTable::validateHeader(const Header &header) const
{
    if (header.magic != kMagic)
        return false;
    if (header.version != kVersion)
        return false;
    if (header.header_len != kHeaderLength)
        return false;
    if (header.pitch.count == 0 || header.roll.count == 0)
        return false;
    if (header.pitch.step_deg == 0 || header.roll.step_deg == 0)
        return false;
    return true;
}

esp_err_t NeckPoseLookupTable::loadFromFile(const char *path)
{
    clear();

    auto attempt_load = [&](const char *candidate, bool warn_missing) -> esp_err_t
    {
        FILE *fp = fopen(candidate, "rb");
        if (!fp)
        {
            if (warn_missing)
            {
                ESP_LOGW(TAG, "Failed to open LUT file %s", candidate);
            }
            return ESP_FAIL;
        }

        Header header{};
        size_t read_bytes = fread(&header, 1, sizeof(header), fp);
        if (read_bytes != sizeof(header))
        {
            ESP_LOGE(TAG, "Failed to read LUT header (%u bytes) from %s", static_cast<unsigned>(read_bytes), candidate);
            fclose(fp);
            return ESP_FAIL;
        }

        if (!validateHeader(header))
        {
            ESP_LOGE(TAG, "Invalid LUT header in %s (magic/version mismatch)", candidate);
            fclose(fp);
            return ESP_ERR_INVALID_STATE;
        }

        size_t entry_count = static_cast<size_t>(header.pitch.count) * static_cast<size_t>(header.roll.count);
        std::vector<Entry> buffer(entry_count);
        size_t expected_bytes = entry_count * sizeof(Entry);
        size_t actual = fread(buffer.data(), 1, expected_bytes, fp);
        fclose(fp);

        if (actual != expected_bytes)
        {
            ESP_LOGE(TAG, "Incomplete LUT body in %s (read=%u expect=%u)", candidate, static_cast<unsigned>(actual), static_cast<unsigned>(expected_bytes));
            return ESP_FAIL;
        }

        uint32_t crc = ComputeCrc(buffer.data(), expected_bytes);
        if (crc != header.table_crc32)
        {
            ESP_LOGE(TAG, "CRC mismatch in %s (file=%08x calc=%08x)", candidate, header.table_crc32, crc);
            return ESP_ERR_INVALID_CRC;
        }

        pitch_axis_ = header.pitch;
        roll_axis_ = header.roll;
        entries_ = std::move(buffer);
        loaded_ = true;
        updateBounds();
        ESP_LOGI(TAG, "Loaded LUT (%u x %u grid) from %s", header.pitch.count, header.roll.count, candidate);
        ESP_LOGI(TAG, "LUT grid: pitch(min=%d,step=%d,count=%d) roll(min=%d,step=%d,count=%d)",
                 static_cast<int>(pitch_axis_.min_deg), static_cast<int>(pitch_axis_.step_deg), static_cast<int>(pitch_axis_.count),
                 static_cast<int>(roll_axis_.min_deg), static_cast<int>(roll_axis_.step_deg), static_cast<int>(roll_axis_.count));
        return ESP_OK;
    };

    esp_err_t err = attempt_load(path, true);
    if (err == ESP_OK)
    {
        return ESP_OK;
    }

    std::string backup_path = std::string(path) + ".bak";
    ESP_LOGW(TAG, "Attempting LUT recovery from backup %s", backup_path.c_str());
    err = attempt_load(backup_path.c_str(), false);
    if (err == ESP_OK)
    {
        if (remove(path) != 0 && errno != ENOENT)
        {
            ESP_LOGW(TAG, "Failed to remove corrupted LUT %s (errno=%d)", path, errno);
        }
        if (rename(backup_path.c_str(), path) == 0)
        {
            ESP_LOGI(TAG, "Restored LUT backup to %s", path);
        }
        else
        {
            ESP_LOGW(TAG, "Failed to promote LUT backup %s -> %s (errno=%d)", backup_path.c_str(), path, errno);
        }
        return ESP_OK;
    }

    ESP_LOGE(TAG, "Failed to load LUT from %s and backup %s", path, backup_path.c_str());
    return err;
}

esp_err_t NeckPoseLookupTable::saveToFile(const char *path) const
{
    const size_t expected_count = static_cast<size_t>(pitch_axis_.count) * static_cast<size_t>(roll_axis_.count);
    if (entries_.empty() || entries_.size() != expected_count)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (!EnsureDirectory(path))
    {
        ESP_LOGE(TAG, "Failed to create directory for %s", path);
        return ESP_FAIL;
    }

    std::string tmp_path = std::string(path) + ".tmp";
    FILE *fp = fopen(tmp_path.c_str(), "wb");
    if (!fp)
    {
        ESP_LOGE(TAG, "Failed to open %s for writing", tmp_path.c_str());
        return ESP_FAIL;
    }

    Header header{};
    header.magic = kMagic;
    header.version = kVersion;
    header.header_len = kHeaderLength;
    header.pitch = pitch_axis_;
    header.roll = roll_axis_;
    header.table_crc32 = ComputeCrc(entries_.data(), entries_.size() * sizeof(Entry));

    // Write header (ensure full write)
    size_t written = fwrite(&header, 1, sizeof(header), fp);
    if (written != sizeof(header))
    {
        ESP_LOGE(TAG, "Failed to write LUT header (written=%u)", static_cast<unsigned>(written));
        fclose(fp);
        remove(tmp_path.c_str());
        return ESP_FAIL;
    }

    // Write body (retry in a loop if partial writes occur)
    size_t body_bytes = entries_.size() * sizeof(Entry);
    const uint8_t *body_ptr = reinterpret_cast<const uint8_t *>(entries_.data());
    size_t remaining = body_bytes;
    while (remaining > 0)
    {
        size_t w = fwrite(body_ptr + (body_bytes - remaining), 1, remaining, fp);
        if (w == 0)
        {
            ESP_LOGE(TAG, "Failed to write LUT body (remaining=%u)", static_cast<unsigned>(remaining));
            fclose(fp);
            remove(tmp_path.c_str());
            return ESP_FAIL;
        }
        remaining -= w;
    }

    if (!FlushFileSync(fp))
    {
        ESP_LOGE(TAG, "Failed to flush LUT file %s", tmp_path.c_str());
        fclose(fp);
        remove(tmp_path.c_str());
        return ESP_FAIL;
    }

    // Verify on-disk size before rename
    long end_pos = ftell(fp);
    fclose(fp);
    const long expected_file_size = static_cast<long>(sizeof(header)) + static_cast<long>(body_bytes);
    if (end_pos != expected_file_size)
    {
        ESP_LOGE(TAG, "LUT tmp size mismatch (got=%ld expect=%ld)", end_pos, expected_file_size);
        remove(tmp_path.c_str());
        return ESP_FAIL;
    }

    std::string backup_path = std::string(path) + ".bak";
    bool backup_created = false;
    if (rename(path, backup_path.c_str()) == 0)
    {
        backup_created = true;
    }
    else if (errno != ENOENT)
    {
        ESP_LOGW(TAG, "Failed to create LUT backup %s -> %s (errno=%d)", path, backup_path.c_str(), errno);
    }

    if (rename(tmp_path.c_str(), path) != 0)
    {
        int first_errno = errno;
        ESP_LOGE(TAG, "Failed to rename %s -> %s (errno=%d)", tmp_path.c_str(), path, first_errno);

        struct stat st{};
        if (stat(path, &st) == 0)
        {
            if (remove(path) == 0)
            {
                if (rename(tmp_path.c_str(), path) == 0)
                {
                    ESP_LOGW(TAG, "Replaced existing LUT by unlink+rename due to errno=%d", first_errno);
                    // On success, clean up backup if we created it earlier
                    if (backup_created)
                    {
                        if (remove(backup_path.c_str()) != 0)
                        {
                            ESP_LOGW(TAG, "Failed to remove LUT backup %s (errno=%d)", backup_path.c_str(), errno);
                        }
                    }
                    ESP_LOGI(TAG, "Saved LUT file %s (entries=%u)", path, static_cast<unsigned>(entries_.size()));
                    return ESP_OK;
                }
                else
                {
                    ESP_LOGE(TAG, "Retry rename after unlink failed %s -> %s (errno=%d)", tmp_path.c_str(), path, errno);
                }
            }
            else
            {
                ESP_LOGW(TAG, "Failed to unlink existing %s (errno=%d)", path, errno);
            }
        }

        // Cleanup tmp and try to restore backup if possible
        remove(tmp_path.c_str());
        if (backup_created)
        {
            if (rename(backup_path.c_str(), path) != 0)
            {
                ESP_LOGW(TAG, "Failed to restore backup %s -> %s (errno=%d)", backup_path.c_str(), path, errno);
            }
        }
        return ESP_FAIL;
    }

    if (backup_created)
    {
        if (remove(backup_path.c_str()) != 0)
        {
            ESP_LOGW(TAG, "Failed to remove LUT backup %s (errno=%d)", backup_path.c_str(), errno);
        }
    }

    ESP_LOGI(TAG, "Saved LUT file %s (entries=%u)", path, static_cast<unsigned>(entries_.size()));
    return ESP_OK;
}

bool NeckPoseLookupTable::interpolate(float pitch_deg, float roll_deg, QueryResult &out) const
{
    if (!loaded_ || entries_.empty())
    {
        return false;
    }

    float p = clamp(pitch_deg, pitch_min_, pitch_max_);
    float r = clamp(roll_deg, roll_min_, roll_max_);

    float pitch_idx = (p - pitch_min_) / static_cast<float>(pitch_axis_.step_deg);
    float roll_idx = (r - roll_min_) / static_cast<float>(roll_axis_.step_deg);

    size_t p0 = static_cast<size_t>(std::floor(pitch_idx));
    size_t r0 = static_cast<size_t>(std::floor(roll_idx));
    size_t p1 = std::min(p0 + 1, static_cast<size_t>(pitch_axis_.count - 1));
    size_t r1 = std::min(r0 + 1, static_cast<size_t>(roll_axis_.count - 1));

    float pitch_frac = pitch_idx - static_cast<float>(p0);
    float roll_frac = roll_idx - static_cast<float>(r0);

    const Entry &e00 = entries_[index(p0, r0)];
    const Entry &e10 = entries_[index(p1, r0)];
    const Entry &e01 = entries_[index(p0, r1)];
    const Entry &e11 = entries_[index(p1, r1)];

    auto valid = [](const Entry &e)
    {
        return (e.flags & 0x1) != 0;
    };

    if (!valid(e00) || !valid(e10) || !valid(e01) || !valid(e11))
    {
        return false;
    }

    auto bilinear = [&](uint16_t Entry::*field)
    {
        float v00 = static_cast<float>(e00.*field);
        float v10 = static_cast<float>(e10.*field);
        float v01 = static_cast<float>(e01.*field);
        float v11 = static_cast<float>(e11.*field);

        float v0 = v00 + (v10 - v00) * pitch_frac;
        float v1 = v01 + (v11 - v01) * pitch_frac;
        return v0 + (v1 - v0) * roll_frac;
    };

    out.servo2_ticks = static_cast<uint16_t>(std::lround(bilinear(&Entry::servo2_ticks)));
    out.servo3_ticks = static_cast<uint16_t>(std::lround(bilinear(&Entry::servo3_ticks)));
    return true;
}

void NeckPoseLookupTable::updateBounds()
{
    pitch_min_ = static_cast<float>(pitch_axis_.min_deg);
    pitch_max_ = pitch_min_ + static_cast<float>(pitch_axis_.step_deg) * (pitch_axis_.count - 1);
    roll_min_ = static_cast<float>(roll_axis_.min_deg);
    roll_max_ = roll_min_ + static_cast<float>(roll_axis_.step_deg) * (roll_axis_.count - 1);
}
