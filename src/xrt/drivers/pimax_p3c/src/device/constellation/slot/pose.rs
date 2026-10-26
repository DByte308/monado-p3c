use super::Slot;
use crate::xrt::*;

impl Slot {
    fn fused(&self, when_ns: i64) -> Option<xrt_space_relation> {
        if self.tracker.is_null() {
            return None;
        }
        let mut relation = xrt_space_relation::default();
        let ret = unsafe { t_constellation_tracker_get_tracked_pose(self.tracker, self.id, when_ns, &mut relation) };
        (ret == 0 && relation.relation_flags.0 != 0).then_some(relation)
    }

    pub fn get_pose(&self, when_ns: i64) -> Option<xrt_space_relation> {
        Some(self.imu_to_device(&self.fused(when_ns)?))
    }

    fn imu_to_device(&self, imu: &xrt_space_relation) -> xrt_space_relation {
        let mut chain = xrt_relation_chain::default();
        let mut out = xrt_space_relation::default();
        unsafe {
            m_relation_chain_push_pose(&mut chain, &self.t_imu_device);
            m_relation_chain_push_relation(&mut chain, imu);
            m_relation_chain_resolve(&chain, &mut out);
        }
        out
    }
}

pub(super) unsafe extern "C" fn slot_get_tracked_pose(
    source: *mut t_constellation_tracker_tracking_source,
    when_ns: i64,
    out: *mut xrt_space_relation,
) {
    let me = unsafe { &*((source as *const u8).sub(std::mem::offset_of!(Slot, source)) as *const Slot) };
    unsafe { *out = me.fused(when_ns).unwrap_or_default() };
}
