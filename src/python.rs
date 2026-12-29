use super::*;
use pyo3::{exceptions::PyValueError, prelude::*};
struct PythonStep<'p>(Bound<'p, PyAny>);
impl Local for PythonStep<'_> {
    fn step(
        &self,
        t: usize,
        i: usize,
        s: &[f64],
        alt: bool,
        near: &[(usize, &[f64])],
    ) -> Result<(State, i64)> {
        let ids: Vec<usize> = near.iter().map(|p| p.0).collect();
        let states: Vec<Vec<f64>> = near.iter().map(|p| p.1.to_vec()).collect();
        self.0
            .call1((t, i, s.to_vec(), alt, ids, states))
            .and_then(|o| o.extract())
            .map_err(|e| format!("step({t},{i}): {e}"))
    }
}
#[pyfunction]
fn build(spec: &str, step: Bound<'_, PyAny>) -> PyResult<String> {
    let req: Spec = serde_json::from_str(spec).map_err(|e| PyValueError::new_err(e.to_string()))?;
    let p = compile(&PythonStep(step), &req).map_err(PyValueError::new_err)?;
    serde_json::to_string(&p).map_err(|e| PyValueError::new_err(e.to_string()))
}
#[pymodule]
fn _core(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(build, m)?)?;
    Ok(())
}
