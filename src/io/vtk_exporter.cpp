// SPDX-License-Identifier: AGPL-3.0-only
#include "io/vtk_exporter.h"

#include <cmath>
#include <cstdio>
#include <iomanip>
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

std::string VtkExporter::exportAssembly3D(const AssemblyContactSolver& assembly) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(5);
  const auto& parts = assembly.parts();
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D Multi-Part Assembly & Contacts\n"
     << "ASCII\n"
     << "DATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << (parts.size() * 8u) << " double\n";
  for (const auto& p : parts) {
    const double hx = 0.5 * p.sx, hy = 0.5 * p.sy, hz = 0.5 * p.sz;
    const double lx[8] = {-hx, +hx, +hx, -hx, -hx, +hx, +hx, -hx};
    const double ly[8] = {-hy, -hy, +hy, +hy, -hy, -hy, +hy, +hy};
    const double lz[8] = {-hz, -hz, -hz, -hz, +hz, +hz, +hz, +hz};
    for (int k = 0; k < 8; ++k) {
      os << (p.x + lx[k]) << ' ' << (p.y + ly[k]) << ' ' << (p.z + lz[k]) << '\n';
    }
  }
  os << "CELLS " << parts.size() << ' ' << (parts.size() * 9u) << '\n';
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const std::size_t b = i * 8u;
    os << "8 " << b << ' ' << (b + 1) << ' ' << (b + 2) << ' ' << (b + 3) << ' '
       << (b + 4) << ' ' << (b + 5) << ' ' << (b + 6) << ' ' << (b + 7) << '\n';
  }
  os << "CELL_TYPES " << parts.size() << '\n';
  for (std::size_t i = 0; i < parts.size(); ++i) os << "12\n";
  os << "CELL_DATA " << parts.size() << '\n'
     << "SCALARS safety_factor double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : parts) os << p.safety_factor << '\n';
  os << "SCALARS peak_stress_mpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& p : parts) os << p.peak_stress_mpa << '\n';
  return os.str();
}

std::string VtkExporter::exportCohesiveFracture3D(const CohesiveFracture3DSolver& solver) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(5);
  const auto& frags = solver.fragments();
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D Cohesive Fracture & Colliding 6-DOF Fragments\n"
     << "ASCII\n"
     << "DATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << (frags.size() * 8u) << " double\n";
  for (const auto& f : frags) {
    const double hx = 0.5 * f.sx, hy = 0.5 * f.sy, hz = 0.5 * f.sz;
    const double lx[8] = {-hx, +hx, +hx, -hx, -hx, +hx, +hx, -hx};
    const double ly[8] = {-hy, -hy, +hy, +hy, -hy, -hy, +hy, +hy};
    const double lz[8] = {-hz, -hz, -hz, -hz, +hz, +hz, +hz, +hz};
    const double qx = f.quat[0], qy = f.quat[1], qz = f.quat[2], qw = f.quat[3];
    for (int k = 0; k < 8; ++k) {
      // Rotate local corner by fragment quaternion
      const double tx = 2.0 * (qy * lz[k] - qz * ly[k]);
      const double ty = 2.0 * (qz * lx[k] - qx * lz[k]);
      const double tz = 2.0 * (qx * ly[k] - qy * lx[k]);
      const double rx = lx[k] + qw * tx + (qy * tz - qz * ty);
      const double ry = ly[k] + qw * ty + (qz * tx - qx * tz);
      const double rz = lz[k] + qw * tz + (qx * ty - qy * tx);
      os << (f.x + rx) << ' ' << (f.y + ry) << ' ' << (f.z + rz) << '\n';
    }
  }
  os << "CELLS " << frags.size() << ' ' << (frags.size() * 9u) << '\n';
  for (std::size_t i = 0; i < frags.size(); ++i) {
    const std::size_t b = i * 8u;
    os << "8 " << b << ' ' << (b + 1) << ' ' << (b + 2) << ' ' << (b + 3) << ' '
       << (b + 4) << ' ' << (b + 5) << ' ' << (b + 6) << ' ' << (b + 7) << '\n';
  }
  os << "CELL_TYPES " << frags.size() << '\n';
  for (std::size_t i = 0; i < frags.size(); ++i) os << "12\n";
  os << "CELL_DATA " << frags.size() << '\n'
     << "SCALARS cluster_id int 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << f.cluster_id << '\n';
  os << "SCALARS detached int 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << (f.detached ? 1 : 0) << '\n';
  os << "SCALARS broken_faces int 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << f.broken_face_count << '\n';
  os << "SCALARS damage_max double 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << f.damage_max << '\n';
  return os.str();
}

std::string VtkExporter::exportTet10Contact3D(const Tet10ContactFemSolver& solver) {
  const auto& nodes = solver.nodes();
  const auto& elems = solver.elements();
  std::ostringstream os;
  os << std::fixed << std::setprecision(6);
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D Tet10 Contact FEM (Quadratic Tetrahedra)\n"
     << "ASCII\nDATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << nodes.size() << " double\n";
  for (const auto& nd : nodes) {
    os << (nd.x0 + nd.ux) << ' ' << (nd.y0 + nd.uy) << ' ' << (nd.z0 + nd.uz) << '\n';
  }
  os << "CELLS " << elems.size() << ' ' << (elems.size() * 11u) << '\n';
  for (const auto& el : elems) {
    os << "10";
    for (int k = 0; k < 10; ++k) os << ' ' << el.nodes[static_cast<std::size_t>(k)];
    os << '\n';
  }
  os << "CELL_TYPES " << elems.size() << '\n';
  for (std::size_t i = 0; i < elems.size(); ++i) os << "24\n";  // VTK_QUADRATIC_TETRA
  os << "CELL_DATA " << elems.size() << '\n'
     << "SCALARS von_mises_mpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : elems) os << (el.von_mises_pa * 1e-6) << '\n';
  os << "SCALARS safety_factor double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : elems) os << el.safety_factor << '\n';
  return os.str();
}

std::string VtkExporter::exportHeFrag3D(const BallisticsV2HeatHeFragSolver& solver) {
  const auto& frags = solver.fragments();
  std::ostringstream os;
  os << std::fixed << std::setprecision(5);
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator 3D HE-FRAG Mott-Gurney Fragments\n"
     << "ASCII\nDATASET POLYDATA\n"
     << "POINTS " << frags.size() << " double\n";
  for (const auto& f : frags) os << f.x << ' ' << f.y << ' ' << f.z << '\n';
  os << "POINT_DATA " << frags.size() << '\n'
     << "SCALARS mass_g double 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << f.mass_g << '\n';
  os << "SCALARS perforated int 1\nLOOKUP_TABLE default\n";
  for (const auto& f : frags) os << (f.perforated ? 1 : 0) << '\n';
  os << "VECTORS velocity_m_s double\n";
  for (const auto& f : frags) os << f.vx << ' ' << f.vy << ' ' << f.vz << '\n';
  return os.str();
}

std::string VtkExporter::exportPvdManifest(
    const std::vector<std::pair<double, std::string>>& frames) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(6);
  os << "<?xml version=\"1.0\"?>\n"
     << "<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
     << "  <Collection>\n";
  for (const auto& fr : frames) {
    os << "    <DataSet timestep=\"" << fr.first << "\" group=\"\" part=\"0\" file=\"" << fr.second << "\"/>\n";
  }
  os << "  </Collection>\n"
     << "</VTKFile>\n";
  return os.str();
}

}  // namespace ms
