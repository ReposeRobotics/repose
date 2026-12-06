//! [`CuAuditedSetpointMuxTask`]: bumpless mux publishing per-cycle arbitration telemetry.

use super::CuSetpointMuxParams;
use super::CuSetpointMuxReport;
use super::CuSetpointMuxTask;
use super::CuSetpointSource;
use crate::CuTrajectoryFollowOutput;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;

/// Deterministic, bumpless mux emitting both the active setpoint and its
/// per-cycle arbitration telemetry.
///
/// Identical in configuration ([`CuSetpointMuxParams`]), arbitration, and
/// bumpless blending to [`CuSetpointMuxTask`], with a second Copper output
/// carrying [`CuSetpointMuxReport`] (and both outputs stamped with the same
/// `Tov`) so `.copper` logs record source ownership and switch reasons on every
/// cycle.
///
/// Also round-trips the switch attribution state through [`Freezable`] with a
/// constant encoded size across all states.
#[derive(Default, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuAuditedSetpointMuxTask<const N: usize> {
    mux: CuSetpointMuxTask<N>,
}

impl<const N: usize> CuAuditedSetpointMuxTask<N> {
    /// Creates an audited mux following the classical source.
    pub fn from_params(params: CuSetpointMuxParams) -> CuResult<Self> {
        Ok(Self {
            mux: CuSetpointMuxTask::from_params(params)?,
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuSetpointMuxParams {
        self.mux.params()
    }

    /// Source the mux currently follows.
    pub fn source(&self) -> CuSetpointSource {
        self.mux.source()
    }

    /// Whether a bumpless blend is in progress.
    pub fn is_blending(&self) -> bool {
        self.mux.is_blending()
    }

    /// Most recent per-cycle arbitration telemetry report.
    pub fn last_report(&self) -> &CuSetpointMuxReport {
        self.mux.last_report()
    }

    /// Evaluates one arbitration cycle, writing the setpoint and telemetry
    /// report into caller-provided buffers without allocating.
    pub fn evaluate(
        &mut self,
        classical: Option<&CuTrajectoryFollowOutput<N>>,
        policy: Option<&CuTrajectoryFollowOutput<N>>,
        now: CuTime,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
        out_report: &mut CuSetpointMuxReport,
    ) {
        self.mux
            .evaluate(classical, policy, now, out_setpoint, out_report);
    }
}

impl<const N: usize> Freezable for CuAuditedSetpointMuxTask<N> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        self.mux.freeze(encoder)?;
        Encode::encode(&self.mux.last_report, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.mux.thaw(decoder)?;
        let report: CuSetpointMuxReport = Decode::decode(decoder)?;
        self.mux.reason = report.reason;
        self.mux.last_report = report;
        Ok(())
    }
}

impl<const N: usize> CuTask for CuAuditedSetpointMuxTask<N> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, CuTrajectoryFollowOutput<N>, CuTrajectoryFollowOutput<N>);
    type Output<'m> = output_msg!(CuTrajectoryFollowOutput<N>, CuSetpointMuxReport);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuSetpointMuxParams>)
            .transpose()?
            .unwrap_or_default();
        Self::from_params(params)
    }

    fn process<'i, 'o>(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let now = self.mux.input_now(ctx, input);
        let mut out = CuTrajectoryFollowOutput::default();
        let mut report = CuSetpointMuxReport::default();
        self.mux.evaluate(
            input.0.payload(),
            input.1.payload(),
            now,
            &mut out,
            &mut report,
        );
        let tov = self.mux.output_tov(input);
        let (setpoint_out, report_out) = output;
        setpoint_out.tov = tov;
        report_out.tov = tov;
        setpoint_out.set_payload(out);
        report_out.set_payload(report);
        Ok(())
    }
}
