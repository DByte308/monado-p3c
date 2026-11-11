use monado_sys::{m_relation_chain_push_pose, m_relation_chain_push_relation, m_relation_chain_resolve, t_constellation_tracker_get_tracked_pose, xrt_relation_chain, xrt_space_relation};
use super::Slot;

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
