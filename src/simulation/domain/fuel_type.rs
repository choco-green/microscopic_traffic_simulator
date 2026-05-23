/// Fuel/powertrain type, used to estimate CO₂ emissions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FuelType {
    #[default]
    Petrol,
    Diesel,
    Hybrid,
    Electric,
}

impl FuelType {
    /// Base tailpipe emission factor in gCO2 per km at the reference speed
    /// of 70 mph.
    ///
    /// These are just an suitable estimation
    fn base_g_per_km(self) -> f32 {
        match self {
            FuelType::Petrol => 185.0,
            FuelType::Diesel => 200.0,
            FuelType::Hybrid => 120.0,
            FuelType::Electric => 0.0,
        }
    }

    /// Estimates vehicle mass in kg from its length using a power-law fit.
    ///
    /// Calibrated to pass through:
    /// - 4.5 m -> 1,500 kg
    /// - 12.0 m -> 20,000 kg
    ///
    /// Formula:
    /// mass = 28.27 * length^2.6407
    pub fn estimate_mass_kg(length_m: f32) -> f32 {
        28.27 * length_m.powf(2.6407)
    }

    /// Precomputes the static part of the emission rate in g/m.
    ///
    /// Combines the base fuel factor with the mass correction, both of which are
    /// constant over the vehicle's lifetime. The per-tick hot path then only needs
    /// to multiply by the speed and acceleration correction terms.
    ///
    /// Eliminates two `powf` calls from the per-tick loop.
    pub fn emission_base_factor(self, length_m: f32) -> f32 {
        if self == FuelType::Electric {
            return 0.0;
        }
        let mass_kg = Self::estimate_mass_kg(length_m);
        let mass_factor = (mass_kg / 1_500.0_f32).powf(0.7);
        self.base_g_per_km() / 1000.0 * mass_factor
    }

    pub fn label(self) -> &'static str {
        match self {
            FuelType::Petrol => "Petrol",
            FuelType::Diesel => "Diesel",
            FuelType::Hybrid => "Hybrid",
            FuelType::Electric => "Electric",
        }
    }
}
