//! Thermistor reading and temperature conversion.
//!
//! Supports NTC thermistors with configurable beta parameter
//! in a voltage divider circuit with known series resistance.

pub use printer_hal::TempChannel;

/// Thermistor calibration parameters.
#[derive(Clone, Copy, Debug)]
pub struct ThermistorParams {
    /// Nominal resistance at 25C in ohms (typically 100_000 for 100K NTC).
    pub r_nominal: f32,
    /// Beta coefficient (typically 3950-4300 for common thermistors).
    pub beta: f32,
    /// Series resistor value in ohms (4700 on Duet 3 Mini 5+).
    pub r_series: f32,
    /// ADC resolution (4095 for 12-bit).
    pub adc_max: f32,
}

impl Default for ThermistorParams {
    fn default() -> Self {
        Self {
            r_nominal: 100_000.0,
            beta: 4267.0,
            r_series: 4700.0,
            adc_max: 4095.0,
        }
    }
}

impl ThermistorParams {
    /// Convert a raw 12-bit ADC reading to temperature in degrees Celsius.
    /// Uses the simplified B-parameter Steinhart-Hart equation.
    pub fn adc_to_celsius(&self, adc_raw: u16) -> f32 {
        if adc_raw == 0 || adc_raw >= self.adc_max as u16 {
            return f32::NAN; // open or shorted thermistor
        }

        let r_therm = self.r_series * (adc_raw as f32) / (self.adc_max - adc_raw as f32);

        // Simplified Steinhart-Hart: 1/T = 1/T0 + (1/B) * ln(R/R0)
        let t0_kelvin: f32 = 298.15; // 25C in Kelvin
        let ln_ratio = libm::logf(r_therm / self.r_nominal);
        let inv_t = (1.0 / t0_kelvin) + (1.0 / self.beta) * ln_ratio;
        let temp_kelvin = 1.0 / inv_t;

        temp_kelvin - 273.15
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ADC reading of a divider whose thermistor has resistance `r`.
    fn adc_for(p: &ThermistorParams, r: f32) -> u16 {
        libm::roundf(p.adc_max * r / (r + p.r_series)) as u16
    }

    #[test]
    fn nominal_resistance_reads_25_c() {
        let p = ThermistorParams::default();
        let t = p.adc_to_celsius(adc_for(&p, p.r_nominal));
        assert!((t - 25.0).abs() < 0.5, "{t}");
    }

    #[test]
    fn beta_equation_at_another_point() {
        let p = ThermistorParams::default();
        // R(T) = R0 * exp(B * (1/T - 1/T0)) at 200 C.
        let t = 473.15_f32;
        let r = p.r_nominal * libm::expf(p.beta * (1.0 / t - 1.0 / 298.15));
        let reading = p.adc_to_celsius(adc_for(&p, r));
        assert!((reading - 200.0).abs() < 2.0, "{reading}");
    }

    #[test]
    fn hotter_means_lower_reading() {
        let p = ThermistorParams::default();
        let mut last = f32::INFINITY;
        for adc in (100..4000).step_by(100) {
            let t = p.adc_to_celsius(adc);
            assert!(t < last, "temperature falls as the reading rises ({adc})");
            last = t;
        }
    }

    #[test]
    fn open_or_shorted_sensor_is_nan() {
        let p = ThermistorParams::default();
        assert!(p.adc_to_celsius(0).is_nan(), "shorted");
        assert!(p.adc_to_celsius(4095).is_nan(), "open");
        assert!(p.adc_to_celsius(u16::MAX).is_nan());
    }
}
