"""Add read-only probes to a build-local copy of the audited PCL template."""
from hashlib import sha256
from pathlib import Path
import sys

source, output = map(Path, sys.argv[1:])
data = source.read_bytes()
if sha256(data).hexdigest() != 'c49cd0c1f7a71dbd32ee69bc212089811c42baa3dd39aca5dd81f64614752e84':
    raise SystemExit(f'Unaudited PCL NDT template: {source}. Disable LIO_NDT_ITERATION_TRACE.')
code = data.decode()


def insert_after(anchor, probe):
    global code
    if code.count(anchor) != 1:
        raise ValueError(anchor)
    code = code.replace(anchor, anchor + '\n' + probe)


insert_after('#define PCL_REGISTRATION_NDT_IMPL_H_', '''
#include <algorithm>
#include <array>
namespace ndt_probe {
struct Row {
  double score, change, translation, rotation, gradient;
  std::size_t supported;
  int trials;
  double sv_max = 0, sv_min = 0;
  const char *line_exit = "initial";
};
struct Sample {
  enum Exit { unknown, zero_direction, nan_direction, small_step, limit, limit_and_step };
  Exit exit = unknown;
  std::array<Row, 36> rows;
  std::size_t count = 0, supported = 0;
  int trials = 0;
  double previous = 0;
  const char *line_exit = "initial";
  void record(double score, double translation, double rotation, double gradient) {
    if (count < rows.size()) {
      rows[count] = {score, count ? score - previous : 0., translation, rotation,
                     gradient, supported, trials};
      rows[count].line_exit = line_exit;
      ++count;
    }
    previous = score;
    trials = 0;
  }
};
inline thread_local Sample sample;
} // namespace ndt_probe
''')
insert_after('  double score = computeDerivatives(score_gradient, hessian, output, transform);',
             '''  auto &probe = ::ndt_probe::sample;
  probe.record(score, 0, 0, score_gradient.norm());''')
insert_after('    double delta_norm = delta.norm();', '''
    if (probe.count) {
      auto &current = probe.rows[probe.count - 1];
      current.sv_max = sv.singularValues()(0);
      current.sv_min = sv.singularValues()(5);
    }''')
insert_after('    if (d_phi_0 == 0) {', '''
      ::ndt_probe::sample.line_exit = "zero_slope";''')
insert_after('  // If inner loop was run then hessian needs to be calculated.', '''
  ::ndt_probe::sample.line_exit = interval_converged ? "interval" :
      step_iterations >= max_step_iterations ? "trial_limit" : "conditions";''')
insert_after('    if (delta_norm == 0 || std::isnan(delta_norm)) {',
             '''      probe.exit = delta_norm == 0 ? ::ndt_probe::Sample::zero_direction
                                   : ::ndt_probe::Sample::nan_direction;''')
insert_after('    nr_iterations_++;', '''
    probe.record(score, std::sqrt(translation_sqr),
                 std::acos(std::clamp(cos_angle, -1., 1.)), score_gradient.norm());''')
insert_after('      converged_ = true;', '''
      using Exit = ::ndt_probe::Sample;
      probe.exit = nr_iterations_ < max_iterations_ ? Exit::small_step :
          (translation_sqr <= transformation_epsilon_ ? Exit::limit_and_step : Exit::limit);''')
insert_after('  double score = 0;', '''  ::ndt_probe::sample.supported = 0;
  ++::ndt_probe::sample.trials;''')
anchor = '    target_cells_.radiusSearch(x_trans_pt, resolution_, neighborhood, distances);'
if code.count(anchor) != 2:
    raise ValueError(anchor)
# Only the derivative pass, never the separate Hessian pass.
code = code.replace(anchor, anchor + '''
    if (!neighborhood.empty()) ++::ndt_probe::sample.supported;''', 1)
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(code)
