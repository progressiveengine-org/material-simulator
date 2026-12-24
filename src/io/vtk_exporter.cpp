// SPDX-License-Identifier: AGPL-3.0-only
#include "io/vtk_exporter.h"

#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

std::string VtkExporter::exportFem3D(const ImplicitFemPhaseField3DSolver& solver) {
  std::ostringstream os;
  const auto& nodes = solver.nodes();
  const auto& elems = solver.elements();

  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D Hex8 Implicit FEM + Phase-Field Fracture\n"
     << "ASCII\n"
     << "DATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << nodes.size() << " double\n";
  for (const auto& nd : nodes) {
    os << (nd.x0 + nd.ux) << ' ' << (nd.y0 + nd.uy) << ' ' << (nd.z0 + nd.uz) << '\n';
  }

  os << "CELLS " << elems.size() << ' ' << (elems.size() * 9u) << '\n';
  for (const auto& el : elems) {
    os << "8";
    for (int k = 0; k < 8; ++k) os << ' ' << el.nodes[static_cast<std::size_t>(k)];
    os << '\n';
  }
  os << "CELL_TYPES " << elems.size() << '\n';
  for (std::size_t i = 0; i < elems.size(); ++i) os << "12\n";  // VTK_HEXAHEDRON

  os << "POINT_DATA " << nodes.size() << '\n'
     << "VECTORS displacement_m double\n";
  for (const auto& nd : nodes) {
    os << nd.ux << ' ' << nd.uy << ' ' << nd.uz << '\n';
  }

  os << "CELL_DATA " << elems.size() << '\n'
     << "SCALARS von_mises_mpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : elems) os << (el.von_mises_pa * 1e-6) << '\n';
  os << "SCALARS phase_field_d double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : elems) os << el.phase_field_d << '\n';
  os << "SCALARS safety_factor double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : elems) os << el.safety_factor << '\n';
  return os.str();
}

std::string VtkExporter::exportMpm3D(const MlsMpm3DContinuumSolver& solver) {
  std::ostringstream os;
  const auto& pts = solver.particles();
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator True 3D MLS-MPM Continuum Particles\n"
     << "ASCII\n"
     << "DATASET POLYDATA\n"
     << "POINTS " << pts.size() << " double\n";
  for (const auto& p : pts) os << p.x << ' ' << p.y << ' ' << p.z << '\n';
  os << "VERTICES " << pts.size() << ' ' << (pts.size() * 2u) << '\n';
  for (std::size_t i = 0; i < pts.size(); ++i) os << "1 " << i << '\n';

  os << "POINT_DATA " << pts.size() << '\n'
     << "VECTORS velocity_m_s double\n";
  for (const auto& p : pts) os << p.vx << ' ' << p.vy << ' ' << p.vz << '\n';
  os << "SCALARS temperature_k double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << p.temperature_k << '\n';
  os << "SCALARS damage double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << p.damage << '\n';
  os << "SCALARS plastic_strain double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << p.equiv_plastic_strain << '\n';
  return os.str();
}

std::string VtkExporter::exportFluid3D(const Fluid3DPhaseSolver& solver) {
  std::ostringstream os;
  const auto& pts = solver.particles();
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D Water / Ice / Steam Hydrodynamics\n"
     << "ASCII\n"
     << "DATASET POLYDATA\n"
     << "POINTS " << pts.size() << " double\n";
  for (const auto& p : pts) os << p.x << ' ' << p.y << ' ' << p.z << '\n';
  os << "VERTICES " << pts.size() << ' ' << (pts.size() * 2u) << '\n';
  for (std::size_t i = 0; i < pts.size(); ++i) os << "1 " << i << '\n';

  os << "POINT_DATA " << pts.size() << '\n'
     << "VECTORS velocity_m_s double\n";
  for (const auto& p : pts) os << p.vx << ' ' << p.vy << ' ' << p.vz << '\n';
  os << "SCALARS temperature_k double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << p.temperature_k << '\n';
  os << "SCALARS pressure_kpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << (p.pressure_pa * 1e-3) << '\n';
  os << "SCALARS phase_id int 1\nLOOKUP_TABLE default\n";
  for (const auto& p : pts) os << static_cast<int>(p.phase) << '\n';
  return os.str();
}

std::string VtkExporter::exportBlast3D(const Blast3DCombustionSolver& solver) {
  std::ostringstream os;
  const auto& cfg = solver.config();
  const std::size_t n = static_cast<std::size_t>(cfg.nx * cfg.ny * cfg.nz);
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D MUSCL-HLLC Compressible Blast & Combustion\n"
     << "ASCII\n"
     << "DATASET STRUCTURED_POINTS\n"
     << "DIMENSIONS " << cfg.nx << ' ' << cfg.ny << ' ' << cfg.nz << '\n'
     << "ORIGIN " << (0.5 * solver.dx()) << ' ' << (0.5 * solver.dy()) << ' ' << (0.5 * solver.dz()) << '\n'
     << "SPACING " << solver.dx() << ' ' << solver.dy() << ' ' << solver.dz() << '\n'
     << "POINT_DATA " << n << '\n'
     << "SCALARS overpressure_kpa double 1\nLOOKUP_TABLE default\n";
  for (int iz = 0; iz < cfg.nz; ++iz) {
    for (int iy = 0; iy < cfg.ny; ++iy) {
      for (int ix = 0; ix < cfg.nx; ++ix) {
        os << ((solver.cellPressurePa(ix, iy, iz) - 101325.0) * 1e-3) << '\n';
      }
    }
  }
  os << "SCALARS temperature_k double 1\nLOOKUP_TABLE default\n";
  for (int iz = 0; iz < cfg.nz; ++iz) {
    for (int iy = 0; iy < cfg.ny; ++iy) {
      for (int ix = 0; ix < cfg.nx; ++ix) {
        os << solver.cellTemperatureK(ix, iy, iz) << '\n';
      }
    }
  }
  return os.str();
}

std::string VtkExporter::exportBuilder3D(const SceneBuilderPhysics& builder) {
  std::ostringstream os;
  const auto& elems = builder.states();
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D World Builder Structure\n"
     << "ASCII\n"
     << "DATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << (elems.size() * 8u) << " double\n";
  for (const auto& e : elems) {
    const double hx = 0.5 * e.sx, hy = 0.5 * e.sy, hz = 0.5 * e.sz;
    const double rad = e.yaw_deg * (3.14159265358979323846 / 180.0);
    const double c = std::cos(rad), s = std::sin(rad);
    const double lx[8] = {-hx, +hx, +hx, -hx, -hx, +hx, +hx, -hx};
    const double ly[8] = {-hy, -hy, +hy, +hy, -hy, -hy, +hy, +hy};
    const double lz[8] = {-hz, -hz, -hz, -hz, +hz, +hz, +hz, +hz};
    for (int k = 0; k < 8; ++k) {
      const double wx = e.sim_x + lx[k] * c - lz[k] * s;
      const double wy = e.sim_y + ly[k];
      const double wz = e.sim_z + lx[k] * s + lz[k] * c;
      os << wx << ' ' << wy << ' ' << wz << '\n';
    }
  }
  os << "CELLS " << elems.size() << ' ' << (elems.size() * 9u) << '\n';
  for (std::size_t i = 0; i < elems.size(); ++i) {
    const std::size_t b = i * 8u;
    os << "8 " << b << ' ' << (b + 1) << ' ' << (b + 2) << ' ' << (b + 3) << ' '
       << (b + 4) << ' ' << (b + 5) << ' ' << (b + 6) << ' ' << (b + 7) << '\n';
  }
  os << "CELL_TYPES " << elems.size() << '\n';
  for (std::size_t i = 0; i < elems.size(); ++i) os << "12\n";
  os << "CELL_DATA " << elems.size() << '\n'
     << "SCALARS safety_factor double 1\nLOOKUP_TABLE default\n";
  for (const auto& e : elems) os << e.safety_factor << '\n';
  os << "SCALARS stress_mpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& e : elems) os << (e.axial_stress_mpa + e.bending_stress_mpa) << '\n';
  return os.str();
}

std::string VtkExporter::exportFem3DCsv(const ImplicitFemPhaseField3DSolver& solver) {
  std::ostringstream os;
  os << "elem_id,gx,gy,gz,von_mises_mpa,phase_field_d,safety_factor,cracked\n";
  const auto& elems = solver.elements();
  for (std::size_t i = 0; i < elems.size(); ++i) {
    const auto& el = elems[i];
    os << i << ',' << el.gx << ',' << el.gy << ',' << el.gz << ','
       << (el.von_mises_pa * 1e-6) << ',' << el.phase_field_d << ','
       << el.safety_factor << ',' << (el.phase_field_d >= 0.5 ? 1 : 0) << '\n';
  }
  return os.str();
}

std::string VtkExporter::exportBuilder3DCsv(const SceneBuilderPhysics& builder) {
  std::ostringstream os;
  os << "id,kind,material,x,y,z,mass_kg,axial_mpa,bending_mpa,safety_factor,failed\n";
  for (const auto& e : builder.states()) {
    os << e.id << ',' << e.kind << ',' << e.material_id << ','
       << e.sim_x << ',' << e.sim_y << ',' << e.sim_z << ','
       << e.mass_kg << ',' << e.axial_stress_mpa << ',' << e.bending_stress_mpa << ','
       << e.safety_factor << ',' << (e.failed ? 1 : 0) << '\n';
  }
  return os.str();
}

}  // namespace ms
