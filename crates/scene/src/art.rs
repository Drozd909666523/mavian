//! Drawing controls sampled at held drawing time, independently of pose tracks.
use mavian_core::{ClockKind, Track};
use mavian_rig::{DrawKind, Drawing, ModelError};
use std::collections::BTreeMap;
#[derive(Clone, Debug, Default)]
pub struct Art {
    pub forms: BTreeMap<String, Track<f64>>,
    /// Discrete world-time changes. Before the first change, use the default path.
    pub drawings: BTreeMap<String, Vec<(f64, String)>>,
}
impl Art {
    pub fn forms_at(&self, w: f64) -> BTreeMap<String, f64> {
        self.forms.iter().map(|(n, t)| (n.clone(), t.at(w))).collect()
    }
    pub fn variant(&self, name: &str, w: f64) -> Option<&str> {
        let track = self.drawings.get(name)?;
        let next = track.partition_point(|(t, _)| *t <= w);
        next.checked_sub(1).map(|i| track[i].1.as_str())
    }
    pub fn variants_at(&self, w: f64) -> BTreeMap<String, String> {
        self.drawings.keys().filter_map(|n| self.variant(n, w).map(|v| (n.clone(), v.to_string()))).collect()
    }
    pub fn validate(&self, drawing: Option<&Drawing>) -> Result<(), ModelError> {
        if self.forms.is_empty() && self.drawings.is_empty() {
            return Ok(());
        }
        let drawing = drawing.ok_or_else(|| ModelError("drawing controls require a model with a vector drawing".into()))?;
        let channels = drawing.channels();
        for (name, track) in &self.forms {
            if !channels.contains(name.as_str()) {
                return Err(ModelError(format!("unknown drawing morph channel '{name}'")));
            }
            let valid = |v: f64| v.is_finite() && (0.0..=1.0).contains(&v);
            match track {
                Track::Const(v) => {
                    if !valid(*v) {
                        return Err(ModelError("drawing morph weights must be in [0,1]".into()));
                    }
                }
                Track::Keys(k) => {
                    if k.clock != ClockKind::World || k.items().is_empty() || k.items().iter().any(|(t, v, _)| !t.is_finite() || !valid(*v)) {
                        return Err(ModelError("drawing morph keys need finite world times and weights in [0,1]".into()));
                    }
                }
            }
        }
        for (name, track) in &self.drawings {
            let index = drawing.part(name).ok_or_else(|| ModelError(format!("unknown drawing part '{name}'")))?;
            let DrawKind::Contour { variants, .. } = &drawing.parts()[index].kind else {
                return Err(ModelError("drawing replacements require a contour part".into()));
            };
            if track.is_empty()
                || track.iter().any(|(t, n)| !t.is_finite() || (n != "default" && !variants.contains_key(n)))
                || track.windows(2).any(|w| w[0].0 >= w[1].0)
            {
                return Err(ModelError(format!("drawing replacements for '{name}' need increasing finite times and known states")));
            }
        }
        Ok(())
    }
}
