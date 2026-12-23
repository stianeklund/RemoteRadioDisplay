#include "flash_write_limit.h"
#include "esp_attr.h"
#include "esp_flash.h"
#include "esp_flash_chips/esp_flash_types.h"
#include "hal/spi_flash_types.h"

static constexpr uint32_t MAX_WRITE_BYTES = 8;

// Copy of the flash driver's function table with only the write size changed
static spi_flash_host_driver_t s_driver;
static decltype(spi_flash_host_driver_t::write_data_slicer) s_default_slicer = nullptr;

static IRAM_ATTR int limited_slicer(spi_flash_host_inst_t *host, uint32_t address, uint32_t len,
                                    uint32_t *align_addr, uint32_t page_size)
{
    return s_default_slicer(host, address, len > MAX_WRITE_BYTES ? MAX_WRITE_BYTES : len, align_addr, page_size);
}

esp_err_t flash_write_limit_install(void)
{
    if (s_default_slicer != nullptr) {
        return ESP_OK;
    }
    if (esp_flash_default_chip == nullptr || esp_flash_default_chip->host == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    s_driver = *esp_flash_default_chip->host->driver;
    s_default_slicer = s_driver.write_data_slicer;
    s_driver.write_data_slicer = limited_slicer;
    esp_flash_default_chip->host->driver = &s_driver;
    return ESP_OK;
}
