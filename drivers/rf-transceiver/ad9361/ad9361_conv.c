
/***************************************************************************//**
 *   @file   ad9361_conv.c
 *   @brief  Implementation of AD9361 Conv Driver.
********************************************************************************
 * Copyright 2014-2015(c) Analog Devices, Inc.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of Analog Devices, Inc. nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY ANALOG DEVICES, INC. “AS IS” AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO
 * EVENT SHALL ANALOG DEVICES, INC. BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*******************************************************************************/

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "ad9361.h"
#include "no_os_delay.h"
#include "ad9361_util.h"
#include "axi_adc_core.h"
#include "app_config.h"

#ifndef AXI_ADC_NOT_PRESENT

#define ADI_REG_ID	0x0004

#define PCORE_VERSION(major, minor, letter) ((major << 16) | (minor << 8) | letter)
#define PCORE_VERSION_MAJOR(version)	(version >> 16)
#define PCORE_VERSION_MINOR(version)	((version >> 8) & 0xff)
#define PCORE_VERSION_LETTER(version)	(version & 0xff)

/**
 * Get the number of PHY channels.
 * @return The number of PHY channels.
 */
static uint32_t ad9361_num_phy_chan(struct axiadc_converter *conv)
{
	if (conv->chip_info->num_channels > 4)
		return 4;
	return conv->chip_info->num_channels;
}

static int32_t ad9361_conv_phy_validate(struct ad9361_rf_phy *phy,
					bool require_rfic)
{
	if (!phy || !phy->adc_conv || !phy->adc_conv->chip_info || !phy->rx_adc ||
	    phy->adc_conv->chip_info->num_channels <= 0 ||
	    phy->adc_conv->chip_info->num_channels > 16 ||
	    !phy->pdata || (require_rfic && !phy->spi))
		return -EINVAL;

	return 0;
}

static int32_t ad9361_timing_analysis_validate(struct ad9361_rf_phy *phy,
						char *buf, int32_t buflen)
{
	if (ad9361_conv_phy_validate(phy, true) < 0 || !buf ||
	    !phy->ref_clk_scale[RX_SAMPL_CLK])
		return -EINVAL;
	if (buflen < AD9361_TIMING_ANALYSIS_BUFFER_SIZE)
		return -ENOSPC;

	return 0;
}

static int32_t ad9361_timing_append(char *buf, size_t buflen, size_t *len,
				    const char *format, ...)
{
	va_list args;
	int32_t written;
	size_t remaining;

	if (!buf || !len || !format || *len >= buflen)
		return -ENOSPC;

	remaining = buflen - *len;
	va_start(args, format);
	written = vsnprintf(buf + *len, remaining, format, args);
	va_end(args);
	if (written < 0)
		return written;
	if ((size_t)written >= remaining) {
		buf[buflen - 1] = '\0';
		return -ENOSPC;
	}

	*len += (size_t)written;
	return 0;
}

static int32_t ad9361_format_timing_report(
	char *buf, size_t buflen, uint32_t sample_rate,
	const uint8_t field[16][16])
{
	int32_t i, j, ret;
	size_t len = 0;

	if (!buf || !field || buflen < AD9361_TIMING_ANALYSIS_BUFFER_SIZE)
		return -ENOSPC;

#define APPEND_TIMING(...) do { \
	ret = ad9361_timing_append(buf, buflen, &len, __VA_ARGS__); \
	if (ret < 0) { \
		buf[0] = '\0'; \
		return ret; \
	} \
} while (0)

	APPEND_TIMING("CLK: %"PRIu32" Hz 'o' = PASS\n", sample_rate);
	APPEND_TIMING("DC");
	for (i = 0; i < 16; i++)
		APPEND_TIMING("%"PRIx32":", i);
	APPEND_TIMING("\n");
	for (i = 0; i < 16; i++) {
		APPEND_TIMING("%"PRIx32":", i);
		for (j = 0; j < 16; j++)
			APPEND_TIMING("%c ", field[i][j] ? '.' : 'o');
		APPEND_TIMING("\n");
	}
	APPEND_TIMING("\n");
#undef APPEND_TIMING

	return (int32_t)len;
}

/**
 * Check PN checker status.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_check_pn(struct ad9361_rf_phy *phy, bool tx,
			       unsigned int delay)
{
	struct axiadc_converter *conv = phy->adc_conv;
	struct axi_adc *axi_adc = phy->rx_adc;
	uint32_t num_chan = ad9361_num_phy_chan(conv);
	uint32_t adi_reg_chan_status;
	uint32_t adi_reg_status;
	uint32_t chan;
	int32_t ret;

	for (chan = 0; chan < num_chan; chan++) {
		ret = axi_adc_write(axi_adc, AXI_ADC_REG_CHAN_STATUS(chan),
				    AXI_ADC_PN_ERR | AXI_ADC_PN_OOS);
		if (ret < 0)
			return ret;
	}
	no_os_mdelay(delay);

	ret = axi_adc_read(axi_adc, AXI_ADC_REG_STATUS, &adi_reg_status);
	if (ret < 0)
		return ret;
	if (!tx && !(adi_reg_status & AXI_ADC_STATUS))
		return 1;

	for (chan = 0; chan < num_chan; chan++) {
		ret = axi_adc_read(axi_adc, AXI_ADC_REG_CHAN_STATUS(chan),
				    &adi_reg_chan_status);
		if (ret < 0)
			return ret;
		if (adi_reg_chan_status)
			return 1;
	}

	return 0;
}

/**
 * HDL loopback enable/disable.
 * @param phy The AD9361 state structure.
 * @param enable Enable/disable option.
 * @return 0 in case of success, negative error code otherwise.
 */
int32_t ad9361_hdl_loopback(struct ad9361_rf_phy *phy, bool enable)
{
	struct axiadc_converter *conv;
	struct axi_adc *rx_adc;
	uint32_t reg, addr;
	uint32_t old_regs[16], new_regs[16], scratch_regs[16];
	bool update_scratch[16] = { false };
	uint32_t version;
	uint32_t chan, num_channels, attempted = 0;
	int32_t ret;

	ret = ad9361_conv_phy_validate(phy, false);
	if (ret < 0)
		return ret;
	conv = phy->adc_conv;
	rx_adc = phy->rx_adc;
	num_channels = conv->chip_info->num_channels;

	ret = axi_adc_read(rx_adc, 0x4000, &version);
	if (ret < 0)
		return ret;

	/* Still there but implemented a bit different */
	if (PCORE_VERSION_MAJOR(version) > 7)
		addr = 0x4418;
	else
		addr = 0x4414;

	for (chan = 0; chan < num_channels; chan++) {
		ret = axi_adc_read(rx_adc, addr + chan * 0x40, &reg);
		if (ret < 0)
			return ret;
		old_regs[chan] = reg;
		scratch_regs[chan] = conv->scratch_reg[chan];

		if (PCORE_VERSION_MAJOR(version) > 7) {
			if (enable && reg != 0x8) {
				scratch_regs[chan] = reg;
				update_scratch[chan] = true;
				reg = 0x8;
			} else if (reg == 0x8) {
				reg = scratch_regs[chan];
			}
		} else {
			/* DAC_LB_ENB If set enables loopback of receive data */
			if (enable)
				reg |= NO_OS_BIT(1);
			else
				reg &= ~NO_OS_BIT(1);
		}
		new_regs[chan] = reg;
	}

	for (chan = 0; chan < num_channels; chan++) {
		attempted = chan + 1;
		ret = axi_adc_write(rx_adc, addr + chan * 0x40, new_regs[chan]);
		if (ret < 0) {
			/* A failed bus write may have reached the core. Restore the
			 * failed lane as well as every preceding lane. */
			while (attempted > 0) {
				uint32_t rollback_chan = --attempted;
				int32_t rollback_ret = axi_adc_write(
					rx_adc, addr + rollback_chan * 0x40,
					old_regs[rollback_chan]);
				if (rollback_ret < 0)
					phy->bist_loopback_valid = false;
			}
			return ret;
		}
	}

	for (chan = 0; chan < num_channels; chan++) {
		if (update_scratch[chan])
			conv->scratch_reg[chan] = scratch_regs[chan];
	}

	return 0;
}

/**
 * Set IO delay.
 * @param st The AXI ADC state structure.
 * @param lane Lane number.
 * @param val Value.
 * @param tx The Synthesizer TX = 1, RX = 0.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_iodelay_set(struct axiadc_state *st, unsigned lane,
				  unsigned val, bool tx)
{
	struct axi_adc *rx_adc = st->phy->rx_adc;

	if (tx) {
		if (PCORE_VERSION_MAJOR(st->pcore_version) > 8) {
			return axi_adc_write(rx_adc,
					     0x4000 + AXI_ADC_REG_DELAY(lane), val);
		} else {
			return -ENODEV;
		}
	} else {
		return axi_adc_idelay_set(rx_adc, lane, val);
	}

	return 0;
}

/**
 * Set midscale IO delay.
 * @param phy The AD9361 state structure.
 * @param tx The Synthesizer TX = 1, RX = 0.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_midscale_iodelay(struct ad9361_rf_phy *phy, bool tx)
{
	struct axiadc_state *st = phy->adc_state;
	int32_t ret = 0, i;

	for (i = 0; i < 7; i++) {
		ret = ad9361_iodelay_set(st, i, 15, tx);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/**
 * Digital tune IO delay.
 * @param phy The AD9361 state structure.
 * @param tx The Synthesizer TX = 1, RX = 0.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_dig_tune_iodelay(struct ad9361_rf_phy *phy, bool tx)
{
	struct axiadc_state *st = phy->adc_state;
	int32_t i, j;
	uint32_t s0, c0;
	uint8_t field[32];

	for (i = 0; i < 7; i++) {
		for (j = 0; j < 32; j++) {
			int32_t ret = ad9361_iodelay_set(st, i, j, tx);
			if (ret < 0)
				return ret;
			no_os_mdelay(1);
			ret = ad9361_check_pn(phy, tx, 10);
			if (ret < 0)
				return ret;
			field[j] = ret;
		}

		c0 = ad9361_find_opt(&field[0], 32, &s0);
		{
			int32_t ret = ad9361_iodelay_set(st, i, s0 + c0 / 2, tx);
			if (ret < 0)
				return ret;
		}

		dev_dbg(&phy->spi->dev,
			"%s Lane %"PRId32", window cnt %"PRIu32" , start %"PRIu32", IODELAY set to %"PRIu32"\n",
			tx ? "TX" : "RX",  i, c0, s0, s0 + c0 / 2);
	}

	return 0;
}

/**
 * Digital tune verbose print.
 * @param phy The AD9361 state structure.
 * @param field Field.
 * @param tx The Synthesizer TX = 1, RX = 0.
 * @return 0 in case of success, negative error code otherwise.
 */
static void ad9361_dig_tune_verbose_print(struct ad9361_rf_phy *phy,
		uint8_t field[][16], bool tx,
		int32_t sel_clk, int32_t sel_data)
{
	int32_t i, j;
	char c;

	printk("SAMPL CLK: %"PRIu32" tuning: %s\n",
	       phy->clks[RX_SAMPL_CLK]->rate, tx ? "TX" : "RX");
	printk("  ");
	for (i = 0; i < 16; i++)
		printk("%"PRIx32":", i);
	printk("\n");

	for (i = 0; i < 2; i++) {
		printk("%"PRIx32":", i);
		for (j = 0; j < 16; j++) {
			if (field[i][j])
				c = '#';
			else if ((i == 0 && j == sel_data) ||
				 (i == 1 && j == sel_clk))
				c = 'O';
			else
				c = 'o';
			printk("%c ", c);
		}
		printk("\n");
	}
}

/**
 * Set intf delay.
 * @param phy The AD9361 state structure.
 */
static int32_t ad9361_set_intf_delay(struct ad9361_rf_phy *phy, bool tx,
				     unsigned int clock_delay,
				     unsigned int data_delay, bool clock_changed,
				     int32_t *cleanup_status_out)
{
	uint8_t old_state;
	int32_t ret, restore_ret, cleanup_status = 0;

	if (clock_changed) {
		ret = ad9361_ensm_read_state_checked(phy, &old_state);
		if (ret < 0)
			return ret;
		ret = ad9361_ensm_force_state_checked(phy, ENSM_STATE_ALERT);
		if (ret < 0) {
			/* A failed force operation may have changed ENSM before its
			 * completion/readback failed. Restore only while the device state
			 * remains known, and preserve both errors independently. */
			if (ad9361_calibration_state_unknown(phy))
				return ret;
			restore_ret = ad9361_ensm_restore_state_checked(phy, old_state);
			if (restore_ret < 0) {
				cleanup_status = restore_ret;
				dev_err(&phy->spi->dev,
					"Failed to restore ENSM after ALERT transition error (%"PRId32")\n",
					restore_ret);
				ad9361_mark_calibration_state_unknown(phy);
			}
			if (cleanup_status_out && *cleanup_status_out >= 0 &&
			    cleanup_status < 0)
				*cleanup_status_out = cleanup_status;
			return ret;
		}
	}
	ret = ad9361_spi_write(phy->spi,
			       REG_RX_CLOCK_DATA_DELAY + (tx ? 1 : 0),
			       RX_DATA_DELAY(data_delay) |
			       DATA_CLK_DELAY(clock_delay));
	if (ret < 0) {
		ad9361_mark_calibration_state_unknown(phy);
		return ret;
	}
	if (clock_changed) {
		restore_ret = ad9361_ensm_restore_state_checked(phy, old_state);
		if (restore_ret < 0) {
			cleanup_status = restore_ret;
			ad9361_mark_calibration_state_unknown(phy);
			ret = restore_ret;
		}
	}
	if (cleanup_status_out && *cleanup_status_out >= 0 &&
	    cleanup_status < 0)
		*cleanup_status_out = cleanup_status;
	return ret;
}

/**
 * Digital interface timing analysis.
 * @param phy The AD9361 state structure.
 * @param buf The buffer.
 * @param buflen The buffer length.
 * @return The size in case of success, negative error code otherwise.
 */
int32_t ad9361_dig_interface_timing_analysis_with_cleanup(
		struct ad9361_rf_phy *phy, char *buf, int32_t buflen,
		int32_t *cleanup_status_out)
{
	uint32_t loopback, bist;
	uint32_t sample_rate;
	uint8_t ensm_state;
	int32_t i, j;
	uint8_t field[16][16];
	uint8_t rx;
	int32_t ret, cleanup_ret = 0, child_cleanup_status;
	int32_t cleanup_status = 0;
	enum ad9361_bist_mode old_prbs_mode;

	if (cleanup_status_out)
		*cleanup_status_out = 0;

#define TIMING_CLEANUP(_expr) do { \
	if (!ad9361_calibration_state_unknown(phy)) { \
		cleanup_ret = (_expr); \
		if (cleanup_ret < 0) { \
			if (cleanup_status == 0) \
				cleanup_status = cleanup_ret; \
			if (ret >= 0) \
				ret = cleanup_ret; \
			ad9361_mark_calibration_state_unknown(phy); \
		} \
	} \
} while (0)

	if (!phy)
		return -EINVAL;
	if (ad9361_calibration_state_unknown(phy))
		return -EIO;
	if (ad9361_operation_busy(phy))
		return -EBUSY;

	ret = ad9361_timing_analysis_validate(phy, buf, buflen);
	if (ret < 0)
		return ret;
	if (!phy->bist_config_valid)
		return -EIO;
	if (!phy->bist_loopback_valid)
		return -EIO;

	dev_dbg(&phy->spi->dev, "%s:\n", __func__);

	loopback = phy->bist_loopback_mode;
	bist = phy->bist_config;
	old_prbs_mode = phy->bist_prbs_mode;
	ret = ad9361_ensm_read_state_checked(phy, &ensm_state);
	if (ret < 0)
		return ret;
	ret = ad9361_spi_read(phy->spi, REG_RX_CLOCK_DATA_DELAY);
	if (ret < 0)
		return ret;
	rx = (uint8_t)ret;

	/* Mute TX, we don't want to transmit the PRBS */
	ret = ad9361_tx_mute(phy, 1);
	if (ret < 0)
		goto cleanup;

	if (!phy->pdata->fdd) {
		ret = ad9361_set_ensm_mode(phy, true, false);
		if (ret < 0)
			goto cleanup;
	}

	ret = ad9361_bist_loopback(phy, 0);
	if (ret < 0)
		goto cleanup;
	ret = ad9361_bist_prbs(phy, BIST_INJ_RX);
	if (ret < 0)
		goto cleanup;

	for (i = 0; i < 16; i++) {
		for (j = 0; j < 16; j++) {
			child_cleanup_status = 0;
			ret = ad9361_set_intf_delay(
				phy, false, i, j, j == 0, &child_cleanup_status);
			if (cleanup_status == 0 && child_cleanup_status < 0)
				cleanup_status = child_cleanup_status;
			if (ret < 0)
				goto cleanup;
			ret = ad9361_check_pn(phy, false, 1);
			if (ret < 0)
				goto cleanup;
			field[j][i] = ret;
		}
	}

	ret = 0;
cleanup:
	TIMING_CLEANUP(ad9361_ensm_force_state_checked(phy, ENSM_STATE_ALERT));
	TIMING_CLEANUP(ad9361_spi_write(phy->spi,
					REG_RX_CLOCK_DATA_DELAY, rx));
	TIMING_CLEANUP(ad9361_bist_loopback(phy, loopback));
	TIMING_CLEANUP(ad9361_bist_prbs(phy, old_prbs_mode));
	if (ad9361_calibration_state_unknown(phy)) {
		phy->bist_config_valid = false;
	} else {
		TIMING_CLEANUP(ad9361_spi_write(phy->spi,
						REG_BIST_CONFIG, bist));
		if (cleanup_ret >= 0 &&
		    !ad9361_calibration_state_unknown(phy)) {
			phy->bist_config = bist;
			phy->bist_config_valid = true;
		} else {
			phy->bist_config_valid = false;
		}
	}
	if (!phy->pdata->fdd) {
		TIMING_CLEANUP(ad9361_set_ensm_mode(
				phy, phy->pdata->fdd, phy->pdata->ensm_pin_ctrl));
	}
	TIMING_CLEANUP(ad9361_ensm_restore_state_checked(phy, ensm_state));
	TIMING_CLEANUP(ad9361_tx_mute(phy, 0));
	#undef TIMING_CLEANUP
	if (cleanup_status_out)
		*cleanup_status_out = cleanup_status;
	if (ret < 0)
		return ret;
	ret = clk_get_rate_checked(phy, phy->ref_clk_scale[RX_SAMPL_CLK],
				   &sample_rate);
	if (ret < 0)
		return ret;

	return ad9361_format_timing_report(buf, (size_t)buflen, sample_rate,
					   field);
}

int32_t ad9361_dig_interface_timing_analysis(struct ad9361_rf_phy *phy,
		char *buf, int32_t buflen)
{
	return ad9361_dig_interface_timing_analysis_with_cleanup(
		phy, buf, buflen, NULL);
}

/**
 * Digital tune delay.
 * @param phy The AD9361 state structure.
 * @param max_freq Maximum frequency.
 * @param flags Flags: BE_VERBOSE, BE_MOREVERBOSE, DO_IDELAY, DO_ODELAY.
 * @param tx Set if TX.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_dig_tune_delay(struct ad9361_rf_phy *phy,
				     uint32_t max_freq, enum dig_tune_flags flags,
				     bool tx, int32_t *cleanup_status)
{
	static const uint32_t rates[3] = {25000000U, 40000000U, 61440000U};
	uint32_t s0, s1, c0, c1;
	uint32_t i, j, r;
	bool half_data_rate;
	uint8_t field[2][16];
	int32_t ret, child_cleanup_status;

	if (((phy->pdata->port_ctrl.pp_conf[2] & LVDS_MODE) ||
	     !phy->pdata->rx2tx2))
		half_data_rate = false;
	else
		half_data_rate = true;

	memset(field, 0, 32);
	for (r = 0; r < (max_freq ? NO_OS_ARRAY_SIZE(rates) : 1); r++) {
		if (max_freq) {
			child_cleanup_status = 0;
			ret = ad9361_set_trx_clock_chain_freq_with_cleanup(
				phy, half_data_rate ? rates[r] / 2 : rates[r],
				&child_cleanup_status);
			if (cleanup_status && *cleanup_status == 0 &&
			    child_cleanup_status < 0)
				*cleanup_status = child_cleanup_status;
			if (ret < 0)
				return ret;
		}

		for (i = 0; i < 2; i++) {
			for (j = 0; j < 16; j++) {
				/*
				 * i == 0: clock delay = 0, data delay from 0 to 15
				 * i == 1: clock delay = 15, data delay from 15 to 0
				 */
				child_cleanup_status = 0;
				ret = ad9361_set_intf_delay(
					phy, tx, i ? 15 : 0, i ? 15 - j : j,
					j == 0, &child_cleanup_status);
				if (cleanup_status && *cleanup_status == 0 &&
				    child_cleanup_status < 0)
					*cleanup_status = child_cleanup_status;
				if (ret < 0)
					return ret;
				ret = ad9361_check_pn(phy, tx, 4);
				if (ret < 0)
					return ret;
				field[i][j] |= ret;
			}
		}

		if ((flags & BE_MOREVERBOSE) && max_freq) {
			ad9361_dig_tune_verbose_print(phy, field, tx, -1, -1);
		}
	}

	c0 = ad9361_find_opt(&field[0][0], 16, &s0);
	c1 = ad9361_find_opt(&field[1][0], 16, &s1);

	if (!c0 && !c1) {
		ad9361_dig_tune_verbose_print(phy, field, tx, -1, -1);
		dev_err(&phy->spi->dev, "%s: Tuning %s FAILED!", __func__,
			tx ? "TX" : "RX");
		return -EIO;
	} else if (flags & BE_VERBOSE) {
		if (c1 > c0)
			ad9361_dig_tune_verbose_print(phy, field, tx, (s1 + c1 / 2), -1);
		else
			ad9361_dig_tune_verbose_print(phy, field, tx, -1, (s0 + c0 / 2));
	}

	child_cleanup_status = 0;
	if (c1 > c0)
		ret = ad9361_set_intf_delay(
			phy, tx, s1 + c1 / 2, 0, true, &child_cleanup_status);
	else
		ret = ad9361_set_intf_delay(
			phy, tx, 0, s0 + c0 / 2, true, &child_cleanup_status);
	if (cleanup_status && *cleanup_status == 0 &&
	    child_cleanup_status < 0)
		*cleanup_status = child_cleanup_status;

	return ret;
}

/**
 * Digital tune RX.
 * @param phy The AD9361 state structure.
 * @param max_freq Maximum frequency.
 * @param flags Flags: BE_VERBOSE, BE_MOREVERBOSE, DO_IDELAY, DO_ODELAY.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_dig_tune_rx(struct ad9361_rf_phy *phy, uint32_t max_freq,
				  enum dig_tune_flags flags,
				  int32_t *cleanup_status)
{
	struct axi_adc *rx_adc = phy->rx_adc;
	int32_t ret, cleanup_ret;

#define DIG_TUNE_RX_CLEANUP(_expr) do { \
	if (!ad9361_calibration_state_unknown(phy)) { \
		cleanup_ret = (_expr); \
		if (cleanup_ret < 0) { \
			if (ret >= 0) \
				ret = cleanup_ret; \
			ad9361_mark_calibration_state_unknown(phy); \
		} \
	} \
} while (0)

	ret = ad9361_bist_loopback(phy, 0);
	if (ret < 0)
		return ret;
	ret = ad9361_bist_prbs(phy, BIST_INJ_RX);
	if (ret < 0)
		return ret;

	ret = ad9361_dig_tune_delay(
		phy, max_freq, flags, false, cleanup_status);
	if (ret >= 0 && (flags & DO_IDELAY))
		ret = ad9361_dig_tune_iodelay(phy, false);

	DIG_TUNE_RX_CLEANUP(axi_adc_write(rx_adc, AXI_ADC_REG_RSTN,
					  AXI_ADC_MMCM_RSTN));
	DIG_TUNE_RX_CLEANUP(axi_adc_write(rx_adc, AXI_ADC_REG_RSTN,
					  AXI_ADC_RSTN | AXI_ADC_MMCM_RSTN));

	#undef DIG_TUNE_RX_CLEANUP
	return ret;
}

/**
 * Digital tune TX.
 * @param phy The AD9361 state structure.
 * @param max_freq Maximum frequency.
 * @param flags Flags: BE_VERBOSE, BE_MOREVERBOSE, DO_IDELAY, DO_ODELAY.
 * @return 0 in case of success, negative error code otherwise.
 */
static int32_t ad9361_dig_tune_tx(struct ad9361_rf_phy *phy, uint32_t max_freq,
				  enum dig_tune_flags flags,
				  int32_t *cleanup_status)
{
	struct axiadc_converter *conv = phy->adc_conv;
	struct axi_adc *rx_adc = phy->rx_adc;
	uint32_t saved_dsel[4], saved_chan_ctrl6[4], saved_chan_ctrl0[4];
	uint32_t chan, num_chan;
	uint32_t hdl_dac_version;
	uint32_t tmp, saved = 0;
	uint32_t saved_channels = 0;
	bool saved_core = false;
	int32_t ret, cleanup_ret;

#define DIG_TUNE_TX_CLEANUP(_expr) do { \
	if (!ad9361_calibration_state_unknown(phy)) { \
		cleanup_ret = (_expr); \
		if (cleanup_ret < 0) { \
			if (ret >= 0) \
				ret = cleanup_ret; \
			ad9361_mark_calibration_state_unknown(phy); \
		} \
	} \
} while (0)

	num_chan = ad9361_num_phy_chan(conv);
	ret = axi_adc_read(rx_adc, 0x4000, &hdl_dac_version);
	if (ret < 0)
		return ret;

	ret = ad9361_bist_prbs(phy, BIST_DISABLE);
	if (ret < 0)
		return ret;
	ret = ad9361_bist_loopback(phy, 1);
	if (ret < 0)
		return ret;
	ret = axi_adc_write(rx_adc, 0x4000 + AXI_ADC_REG_RSTN,
			    AXI_ADC_RSTN | AXI_ADC_MMCM_RSTN);
	if (ret < 0)
		return ret;

	for (chan = 0; chan < num_chan; chan++) {
		ret = axi_adc_read(rx_adc, AXI_ADC_REG_CHAN_CNTRL(chan),
				   &saved_chan_ctrl0[chan]);
		if (ret < 0)
			goto tx_cleanup;
		ret = axi_adc_read(rx_adc, 0x4414 + chan * 0x40,
				   &saved_chan_ctrl6[chan]);
		if (ret < 0)
			goto tx_cleanup;
		if (PCORE_VERSION_MAJOR(hdl_dac_version) > 7) {
			ret = axi_adc_read(rx_adc, 0x4418 + chan * 0x40,
					   &saved_dsel[chan]);
			if (ret < 0)
				goto tx_cleanup;
		} else {
			saved_dsel[chan] = 0;
		}
		saved_channels = chan + 1;
		ret = axi_adc_write(rx_adc, AXI_ADC_REG_CHAN_CNTRL(chan),
				    AXI_ADC_FORMAT_SIGNEXT | AXI_ADC_FORMAT_ENABLE |
				    AXI_ADC_ENABLE | AXI_ADC_IQCOR_ENB);
		if (ret < 0)
			goto tx_cleanup;
		ret = axi_adc_set_pnsel(phy->rx_adc, chan, AXI_ADC_PN_CUSTOM);
		if (ret < 0)
			goto tx_cleanup;
		if (PCORE_VERSION_MAJOR(hdl_dac_version) > 7) {
			ret = axi_adc_write(rx_adc, 0x4418 + chan * 0x40, 9);
			if (ret < 0)
				goto tx_cleanup;
			ret = axi_adc_write(rx_adc, 0x4414 + chan * 0x40, 0);
			if (ret < 0)
				goto tx_cleanup;
			ret = axi_adc_write(rx_adc, 0x4044, 1);
			if (ret < 0)
				goto tx_cleanup;
		} else {
			ret = axi_adc_write(rx_adc, 0x4414 + chan * 0x40, 1);
			if (ret < 0)
				goto tx_cleanup;
		}
	}
	if (PCORE_VERSION_MAJOR(hdl_dac_version) < 8) {
		ret = axi_adc_read(rx_adc, 0x4048, &tmp);
		if (ret < 0)
			goto tx_cleanup;
		saved = tmp;
		saved_core = true;
		tmp &= ~0xF;
		tmp |= 1;
		ret = axi_adc_write(rx_adc, 0x4048, tmp);
		if (ret < 0)
			goto tx_cleanup;
	}

	ret = ad9361_dig_tune_delay(
		phy, max_freq, flags, true, cleanup_status);
	if (ret >= 0 && (flags & DO_ODELAY))
		ret = ad9361_dig_tune_iodelay(phy, true);

tx_cleanup:
	if (saved_core) {
		DIG_TUNE_TX_CLEANUP(axi_adc_write(rx_adc, 0x4048, saved));
	}
	for (chan = 0; chan < saved_channels; chan++) {
		DIG_TUNE_TX_CLEANUP(axi_adc_write(rx_adc,
						  AXI_ADC_REG_CHAN_CNTRL(chan),
						  saved_chan_ctrl0[chan]));
		DIG_TUNE_TX_CLEANUP(axi_adc_set_pnsel(phy->rx_adc, chan,
						      AXI_ADC_PN9));
		if (PCORE_VERSION_MAJOR(hdl_dac_version) > 7) {
			DIG_TUNE_TX_CLEANUP(axi_adc_write(rx_adc,
							  0x4418 + chan * 0x40,
							  saved_dsel[chan]));
			DIG_TUNE_TX_CLEANUP(axi_adc_write(rx_adc, 0x4044, 1));
		}
		DIG_TUNE_TX_CLEANUP(axi_adc_write(rx_adc,
						  0x4414 + chan * 0x40,
						  saved_chan_ctrl6[chan]));
	}

	#undef DIG_TUNE_TX_CLEANUP
	return ret;
}

/**
 * Digital tune.
 * @param phy The AD9361 state structure.
 * @param max_freq Maximum frequency.
 * @param flags Flags: BE_VERBOSE, BE_MOREVERBOSE, DO_IDELAY, DO_ODELAY.
 * @return 0 in case of success, negative error code otherwise.
 */
int32_t ad9361_dig_tune_with_cleanup(
		struct ad9361_rf_phy *phy, uint32_t max_freq,
		enum dig_tune_flags flags, int32_t *cleanup_status_out)
{
	struct axi_adc *rx_adc;
	uint32_t loopback, bist;
	uint8_t ensm_state;
	enum ad9361_bist_mode old_prbs_mode;
	bool restore = false;
	bool tx_muted = false;
	uint32_t tuned_rx_delay, tuned_tx_delay;
	int32_t ret = 0, cleanup_ret = 0, cleanup_status = 0;
	if (cleanup_status_out)
		*cleanup_status_out = 0;

#define TUNE_CLEANUP(_expr) do { \
	if (ad9361_calibration_state_unknown(phy)) { \
		if (cleanup_status == 0) \
			cleanup_status = -EIO; \
	} else { \
		cleanup_ret = (_expr); \
		if (cleanup_ret < 0) { \
			if (cleanup_status == 0) \
				cleanup_status = cleanup_ret; \
			ad9361_mark_calibration_state_unknown(phy); \
		} \
	} \
} while (0)

	if (!phy)
		return -EINVAL;
	if (ad9361_calibration_state_unknown(phy))
		return -EIO;
	if (ad9361_operation_busy(phy))
		return -EBUSY;

	ret = ad9361_conv_phy_validate(phy, true);
	if (ret < 0)
		return ret;
	if (!phy->bist_config_valid)
		return -EIO;
	if (!phy->bist_loopback_valid)
		return -EIO;
	rx_adc = phy->rx_adc;

	dev_dbg(&phy->spi->dev, "%s: freq %"PRIu32" flags 0x%X\n", __func__,
		max_freq, flags);

	ret = ad9361_ensm_read_state_checked(phy, &ensm_state);
	if (ret < 0)
		return ret;

	if (phy->pdata->dig_interface_tune_skipmode == 2 ||
	    (flags & RESTORE_DEFAULT)) {
		/* skip completely and use defaults */
		restore = true;
	} else {
		loopback = phy->bist_loopback_mode;
		bist = phy->bist_config;
		old_prbs_mode = phy->bist_prbs_mode;

		/* Mute TX, we don't want to transmit the PRBS */
		ret = ad9361_tx_mute(phy, 1);
		/* The attenuation write can reach the RFIC and then lose its
		 * completion response. The saved values are valid in that case, so
		 * cleanup must still attempt to unmute even though this call failed. */
		tx_muted = phy->tx_mute_restore_valid;
		if (ret < 0)
			goto tune_cleanup;

		if (!phy->pdata->fdd) {
			ret = ad9361_set_ensm_mode(phy, true, false);
			if (ret < 0)
				goto tune_cleanup;
		}

		if (flags & DO_IDELAY) {
			ret = ad9361_midscale_iodelay(phy, false);
			if (ret < 0)
				goto tune_cleanup;
		}

		if (flags & DO_ODELAY) {
			ret = ad9361_midscale_iodelay(phy, true);
			if (ret < 0)
				goto tune_cleanup;
		}

		ret = ad9361_dig_tune_rx(phy, max_freq, flags,
					 &cleanup_status);
		if (ret == 0 && !phy->pdata->dig_interface_tune_skipmode)
			ret = ad9361_dig_tune_tx(phy, max_freq, flags,
						 &cleanup_status);

	tune_cleanup:
		TUNE_CLEANUP(ad9361_bist_loopback(phy, loopback));
		TUNE_CLEANUP(ad9361_bist_prbs(phy, old_prbs_mode));
		if (ad9361_calibration_state_unknown(phy)) {
			phy->bist_config_valid = false;
		} else {
			TUNE_CLEANUP(ad9361_spi_write(phy->spi,
						      REG_BIST_CONFIG, bist));
			if (cleanup_ret >= 0 &&
			    !ad9361_calibration_state_unknown(phy)) {
				phy->bist_config = bist;
				phy->bist_config_valid = true;
			} else {
				phy->bist_config_valid = false;
			}
		}

		/* A bus/timeout failure may leave only some interface-delay
		 * registers programmed. Never read that partial state back into the
		 * persistent tuning baseline as if the calibration had succeeded. */
		if (ret < 0)
			restore = true;
	}

	if (restore) {
		TUNE_CLEANUP(ad9361_ensm_force_state_checked(
			     phy, ENSM_STATE_ALERT));
		TUNE_CLEANUP(ad9361_spi_write(phy->spi,
					      REG_RX_CLOCK_DATA_DELAY,
					      phy->pdata->port_ctrl.rx_clk_data_delay));
		TUNE_CLEANUP(ad9361_spi_write(phy->spi,
					      REG_TX_CLOCK_DATA_DELAY,
					      phy->pdata->port_ctrl.tx_clk_data_delay));
	} else if (!(flags & SKIP_STORE_RESULT)) {
		cleanup_ret = ad9361_spi_read(phy->spi, REG_RX_CLOCK_DATA_DELAY);
		if (cleanup_ret < 0) {
			if (ret >= 0)
				ret = cleanup_ret;
			if (cleanup_status == 0)
				cleanup_status = cleanup_ret;
			ad9361_mark_calibration_state_unknown(phy);
		} else {
			tuned_rx_delay = (uint32_t)cleanup_ret;
			cleanup_ret = ad9361_spi_read(phy->spi,
						      REG_TX_CLOCK_DATA_DELAY);
			if (cleanup_ret < 0) {
				if (ret >= 0)
					ret = cleanup_ret;
				if (cleanup_status == 0)
					cleanup_status = cleanup_ret;
				ad9361_mark_calibration_state_unknown(phy);
			} else {
				tuned_tx_delay = (uint32_t)cleanup_ret;
				phy->pdata->port_ctrl.rx_clk_data_delay =
					tuned_rx_delay;
				phy->pdata->port_ctrl.tx_clk_data_delay =
					tuned_tx_delay;
			}
		}
	}

	if (!phy->pdata->fdd) {
		TUNE_CLEANUP(ad9361_set_ensm_mode(phy, phy->pdata->fdd,
						  phy->pdata->ensm_pin_ctrl));
	}
	TUNE_CLEANUP(ad9361_ensm_restore_state_checked(phy, ensm_state));

	TUNE_CLEANUP(axi_adc_write(rx_adc, AXI_ADC_REG_RSTN,
				   AXI_ADC_MMCM_RSTN));
	TUNE_CLEANUP(axi_adc_write(rx_adc, AXI_ADC_REG_RSTN,
				   AXI_ADC_RSTN | AXI_ADC_MMCM_RSTN));

	if (tx_muted) {
		TUNE_CLEANUP(ad9361_tx_mute(phy, 0));
	}

#undef TUNE_CLEANUP
	if (ad9361_calibration_state_unknown(phy) && cleanup_status == 0)
		cleanup_status = -EIO;
	if (cleanup_status_out)
		*cleanup_status_out = cleanup_status;
	return ret < 0 ? ret : cleanup_status;
}

int32_t ad9361_dig_tune(struct ad9361_rf_phy *phy, uint32_t max_freq,
			enum dig_tune_flags flags)
{
	return ad9361_dig_tune_with_cleanup(phy, max_freq, flags, NULL);
}

static int32_t ad9361_post_setup_validate(struct ad9361_rf_phy *phy)
{
	return ad9361_conv_phy_validate(phy, true);
}

/**
* Setup the AD9361 device.
* @param phy The AD9361 state structure.
* @return 0 in case of success, negative error code otherwise.
*/
int32_t ad9361_post_setup_with_cleanup(
		struct ad9361_rf_phy *phy, int32_t *cleanup_status_out)
{
	struct axiadc_converter *conv;
	struct axi_adc *rx_adc;
	int32_t rx2tx2;
	uint32_t tmp, num_chan, flags, id, i;
	uint8_t saved_skipmode;
	int32_t ret, cleanup_status = 0, child_cleanup_status;

	if (cleanup_status_out)
		*cleanup_status_out = 0;

	if (!phy)
		return -EINVAL;
	if (ad9361_calibration_state_unknown(phy))
		return -EIO;
	if (ad9361_operation_busy(phy))
		return -EBUSY;

	ret = ad9361_post_setup_validate(phy);
	if (ret < 0)
		return ret;

	conv = phy->adc_conv;
	rx_adc = phy->rx_adc;
	rx2tx2 = phy->pdata->rx2tx2;
	saved_skipmode = phy->pdata->dig_interface_tune_skipmode;

#define POST_SETUP_TRY(call) do { \
	ret = (call); \
	if (ret < 0) \
		goto out; \
} while (0)

	num_chan = ad9361_num_phy_chan(conv);

	POST_SETUP_TRY(axi_adc_write(rx_adc, AXI_ADC_REG_CNTRL,
				     rx2tx2 ? 0 : AXI_ADC_R1_MODE));
	POST_SETUP_TRY(axi_adc_read(rx_adc, 0x4048, &tmp));

	bool half_rate = phy->pdata->axi_half_dac_rate_en;
	bool lvds      = !!(phy->pdata->port_ctrl.pp_conf[2] & LVDS_MODE);

	if (!rx2tx2) {
		POST_SETUP_TRY(axi_adc_write(rx_adc, 0x4048,
					     tmp | NO_OS_BIT(5))); /* R1_MODE */
		if (!half_rate)
			POST_SETUP_TRY(axi_adc_write(rx_adc, 0x404c,
						     lvds ? 1 : 0)); /* RATE */
		else
			POST_SETUP_TRY(axi_adc_write(rx_adc, 0x404c, 0));
	} else {
		tmp &= ~NO_OS_BIT(5);
		POST_SETUP_TRY(axi_adc_write(rx_adc, 0x4048, tmp));
		if (!half_rate)
			POST_SETUP_TRY(axi_adc_write(rx_adc, 0x404c,
						     lvds ? 3 : 1)); /* RATE */
		else
			POST_SETUP_TRY(axi_adc_write(rx_adc, 0x404c, 1));
	}

#ifdef ALTERA_PLATFORM
	/* Stale old-API call upstream (axiadc_write(st, ...)); same register,
	 * same value through the current API. */
	POST_SETUP_TRY(axi_adc_write(rx_adc, 0x404c, 1));
#endif

	for (i = 0; i < num_chan; i++) {
		POST_SETUP_TRY(axi_adc_write(rx_adc, AXI_ADC_REG_CHAN_CNTRL_1(i),
					     AXI_ADC_DCFILT_OFFSET(0)));
		POST_SETUP_TRY(axi_adc_write(rx_adc, AXI_ADC_REG_CHAN_CNTRL_2(i),
					     (i & 1) ? 0x00004000 : 0x40000000));
		POST_SETUP_TRY(axi_adc_write(rx_adc, AXI_ADC_REG_CHAN_CNTRL(i),
					     AXI_ADC_FORMAT_SIGNEXT |
					     AXI_ADC_FORMAT_ENABLE |
					     AXI_ADC_ENABLE | AXI_ADC_IQCOR_ENB));
	}

	flags = 0x0;

	/*
	 * when bb_clk_change_dig_tune_en is set, force SKIP_ALL during
	 * post_setup so that the dig_tune call here acts only as an initial
	 * baseline and the real re-tune happens each time the BB clock changes.
	 */
	if (phy->pdata->bb_clk_change_dig_tune_en)
		phy->pdata->dig_interface_tune_skipmode = 2; /* SKIP_ALL */

	POST_SETUP_TRY(axi_adc_read(rx_adc, ADI_REG_ID, &id));
	child_cleanup_status = 0;
	ret = ad9361_dig_tune_with_cleanup(
		phy, 61440000, (id) ? flags | RESTORE_DEFAULT : flags,
		&child_cleanup_status);
	if (cleanup_status == 0 && child_cleanup_status < 0)
		cleanup_status = child_cleanup_status;
	if (ret < 0)
		goto out;

	if (flags & (DO_IDELAY | DO_ODELAY)) {
		child_cleanup_status = 0;
		ret = ad9361_dig_tune_with_cleanup(
			phy, 61440000,
			(id) ? flags | RESTORE_DEFAULT | BE_VERBOSE :
			flags | BE_VERBOSE, &child_cleanup_status);
		if (cleanup_status == 0 && child_cleanup_status < 0)
			cleanup_status = child_cleanup_status;
		if (ret < 0)
			goto out;
	}

	child_cleanup_status = 0;
	ret = ad9361_set_trx_clock_chain_with_cleanup(
		phy, phy->pdata->rx_path_clks, phy->pdata->tx_path_clks,
		&child_cleanup_status);
	if (cleanup_status == 0 && child_cleanup_status < 0)
		cleanup_status = child_cleanup_status;
	if (ret < 0)
		goto out;
	ret = ad9361_ensm_force_state_checked(phy, ENSM_STATE_ALERT);
	if (ret < 0)
		goto out;
	ret = ad9361_ensm_restore_prev_state_checked(phy);

out:
	/* restore skipmode so subsequent BB clock changes tune correctly */
	if (phy->pdata->bb_clk_change_dig_tune_en)
		phy->pdata->dig_interface_tune_skipmode = saved_skipmode;
	#undef POST_SETUP_TRY
	if (cleanup_status_out)
		*cleanup_status_out = cleanup_status;
	if (ret >= 0 && cleanup_status < 0)
		ret = cleanup_status;

	return ret;
}

int32_t ad9361_post_setup(struct ad9361_rf_phy *phy)
{
	return ad9361_post_setup_with_cleanup(phy, NULL);
}
#else
/**
 * HDL loopback enable/disable.
 * @param phy The AD9361 state structure.
 * @param enable Enable/disable option.
 * @return 0 in case of success, negative error code otherwise.
 */
int32_t ad9361_hdl_loopback(struct ad9361_rf_phy *phy, bool enable)
{
	return -ENODEV;
}

/**
 * Digital tune.
 * @param phy The AD9361 state structure.
 * @param max_freq Maximum frequency.
 * @param flags Flags: BE_VERBOSE, BE_MOREVERBOSE, DO_IDELAY, DO_ODELAY.
 * @return 0 in case of success, negative error code otherwise.
 */
int32_t ad9361_dig_tune(struct ad9361_rf_phy *phy, uint32_t max_freq,
			enum dig_tune_flags flags)
{
	return 0;
}

/**
* Setup the AD9361 device.
* @param phy The AD9361 state structure.
* @return 0 in case of success, negative error code otherwise.
*/
int32_t ad9361_post_setup(struct ad9361_rf_phy *phy)
{
	return 0;
}
#endif
