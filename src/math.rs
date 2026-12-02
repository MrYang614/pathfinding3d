use crate::impls::{PolygonInput, Vec3};

pub(crate) fn clamp(value: f64, min_v: f64, max_v: f64) -> f64 {
    value.max(min_v).min(max_v)
}

pub(crate) fn vequal(a: &Vec3, b: &Vec3) -> bool {
    a.distance_squared(*b) < 0.0001
}

pub(crate) fn judge_dir(a: &Vec3, b: &Vec3, c: &Vec3) -> f64 {
    (*b - *a).cross(*c - *a).y
}

pub(crate) fn is_point_in_triangle(a: Vec3, b: Vec3, c: Vec3, pt: Vec3) -> bool {
    let ab = b - a;
    let bc = c - b;
    let ca = a - c;
    let ap = pt - a;
    let bp = pt - b;
    let cp = pt - c;
    let cross_ab = ab.cross(ap);
    let cross_bc = bc.cross(bp);
    let cross_ca = ca.cross(cp);
    (cross_ab.y >= 0.0 && cross_bc.y >= 0.0 && cross_ca.y >= 0.0)
        || (cross_ab.y <= 0.0 && cross_bc.y <= 0.0 && cross_ca.y <= 0.0)
}

pub(crate) fn point_to_plane_distance(p: &Vec3, a: &Vec3, b: &Vec3, c: &Vec3) -> f64 {
    let n = (*b - *a).cross(*c - *a);
    let len = n.length_squared().sqrt();
    if len == 0.0 {
        return 0.0;
    }
    n.dot(*p - *a) / len
}

/// Certifies membership using the vertices or the interior of an axis-aligned face.
/// Points near an edge can be resolved by the exact projection.
fn is_definitely_on_triangle(vertices: [Vec3; 3], point: Vec3) -> bool {
    if vertices.contains(&point) {
        return true;
    }
    let Some(axis) = (0..3).find(|&axis| vertices.iter().all(|v| v[axis] == point[axis])) else {
        return false;
    };
    let x = (axis + 1) % 3;
    let y = (axis + 2) % 3;
    let side = |a: Vec3, b: Vec3| {
        let left = (b[x] - a[x]) * (point[y] - a[y]);
        let right = (b[y] - a[y]) * (point[x] - a[x]);
        let det = left - right;
        // Bound the error from the differences, products and final subtraction.
        let error = (left.abs() + right.abs()).max(f64::MIN_POSITIVE) * (8.0 * f64::EPSILON);
        (det > error, det < -error)
    };
    let [a, b, c] = vertices;
    let sides = [side(a, b), side(b, c), side(c, a)];
    sides.iter().all(|s| s.0) || sides.iter().all(|s| s.1)
}

use exact::SurfaceProjection;

/// A closed interval containing the squared distance to a triangle. Its
/// endpoints are for selection only. Returned coordinates use an exact projection.
pub(crate) struct SurfaceCandidate {
    vertices: [Vec3; 3],
    /// The closest point on the triangle's bounding box, if certified on the triangle.
    pub(crate) box_point: Option<Vec3>,
    lower: f64,
    pub(crate) upper_squared: f64,
    exact: Option<SurfaceProjection>,
}

impl SurfaceCandidate {
    pub(crate) fn new(query: Vec3, vertices: [Vec3; 3], clamped_query: Vec3) -> Self {
        let box_point = is_definitely_on_triangle(vertices, clamped_query).then(|| {
            // Keep signed zeros on the surface. Off the surface, an exact zero rounds to +0.
            if clamped_query == query {
                query
            } else {
                clamped_query + Vec3::ZERO
            }
        });
        let (lower, upper_squared) = if let Some(point) = box_point {
            let squared = point.distance_squared(query);
            let error = squared * (8.0 * f64::EPSILON) + f64::MIN_POSITIVE;
            (squared - error, squared + error)
        } else {
            squared_distance_bounds(vertices.map(|vertex| vertex - query))
        };
        let mut candidate = Self {
            vertices,
            box_point,
            lower: lower.max(0.0),
            upper_squared,
            exact: None,
        };
        // A sloped face can contain the query even if no other face is close
        // enough to trigger an exact distance comparison.
        if box_point.is_none()
            && clamped_query == query
            && candidate.lower == 0.0
            && candidate.exact(query).is_on_surface()
        {
            candidate.box_point = Some(query);
        }
        candidate
    }

    fn exact(&mut self, query: Vec3) -> &SurfaceProjection {
        self.exact
            .get_or_insert_with(|| SurfaceProjection::on_triangle(&query, self.vertices))
    }

    pub(crate) fn is_closer_than(&mut self, query: Vec3, other: &mut Self) -> bool {
        if self.upper_squared < other.lower {
            return true;
        }
        if self.lower > other.upper_squared
            || self.box_point.is_some() && self.box_point == other.box_point
        {
            return false;
        }
        self.exact(query).is_closer_than(other.exact(query))
    }

    pub(crate) fn into_point(self, query: Vec3) -> Vec3 {
        if let Some(point) = self.box_point {
            return point;
        }
        self.exact
            .unwrap_or_else(|| SurfaceProjection::on_triangle(&query, self.vertices))
            .into_point()
    }
}

/// Bounds the distance from the origin to the triangle, including rounding
/// when translating its vertices into query-relative coordinates.
fn squared_distance_bounds(vertices: [Vec3; 3]) -> (f64, f64) {
    let [a, b, c] = vertices;
    let scale = a.abs().max(b.abs()).max(c.abs()).max_element();
    // Translation and interpolation with convex weights perturb each coordinate
    // by at most 16 eps * scale (two edge differences, products and sums).
    // At magnitude <= scale this contributes under 128 eps * scale² to |p|².
    // The larger allowance also covers both dot products below. The floor on
    // scale² covers subnormals; overflow leaves the candidate unresolved.
    let error = 512.0 * (scale * scale).max(f64::MIN_POSITIVE) * f64::EPSILON;
    if error.is_infinite() {
        return (0.0, f64::INFINITY);
    }
    let point = approximate_surface_point(vertices);
    let squared = point.length_squared();
    // Expand |x|² around point for any x on the triangle. Dropping the
    // nonnegative |x - point|² term gives a lower bound whose linear term
    // attains its minimum at a vertex. A convex point supplies the upper bound.
    let support = vertices.map(|v| point.dot(v - point));
    let minimum = support[0].min(support[1]).min(support[2]);
    (squared + 2.0 * minimum - error, squared + error)
}

/// Only the convex weights need to be valid. An inaccurate choice of face or
/// edge widens the distance interval and is resolved by exact comparison.
fn approximate_surface_point([a, b, c]: [Vec3; 3]) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let normal = ab.cross(ac);
    let determinant = normal.length_squared();
    let u = -a.dot(ac.cross(normal)) / determinant;
    let v = -a.dot(normal.cross(ab)) / determinant;
    // Strict inequality ensures that even the exact sum of the two rounded
    // weights is at most one. Boundary cases can use an edge instead.
    if u >= 0.0 && v >= 0.0 && u + v < 1.0 {
        return a + ab * u + ac * v;
    }
    let mut best = a;
    let mut best_squared = a.length_squared();
    for (start, edge) in [(a, ab), (a, ac), (b, c - b)] {
        let t = (-start.dot(edge) / edge.length_squared()).clamp(0.0, 1.0);
        let point = start + edge * t;
        let squared = point.length_squared();
        if squared < best_squared {
            best = point;
            best_squared = squared;
        }
    }
    best
}

mod exact {
    use super::Vec3;
    use num_bigint::BigInt;
    use num_rational::{BigRational, Ratio};
    use num_traits::float::FloatCore;
    use num_traits::{Num, RefNum, ToPrimitive, Zero};
    use std::cell::OnceCell;
    use std::iter::Sum;
    use std::ops::Shl;

    type Point<T> = [T; 3];
    type DecodedPoint = Point<(i64, i16)>;

    enum Coordinates {
        Compact(Point<i128>, i128),
        Wide(Point<BigInt>, BigInt),
    }

    /// An exact point on a finite, closed triangle. Each world coordinate equals
    /// its integer numerator divided by the common positive denominator, times
    /// the binary unit `2^exponent` used for the query.
    pub(crate) struct SurfaceProjection {
        coordinates: Coordinates,
        exponent: i16,
        query: Vec3,
        distance_squared: OnceCell<BigRational>,
    }

    impl SurfaceProjection {
        /// Projects onto the triangle, treating collinear or coincident vertices as a segment or point.
        pub(crate) fn on_triangle(position: &Vec3, triangle: [Vec3; 3]) -> Self {
            let vertices = triangle.map(decode_point);
            let query = decode_point(*position);
            let mesh_exponent = vertices
                .iter()
                .flatten()
                .map(|&(_, e)| e)
                .min()
                .unwrap_or(0);
            let exponent = query.iter().map(|&(_, e)| e).fold(mesh_exponent, i16::min);
            let mesh_bits = vertices
                .iter()
                .map(|p| point_bits(p, mesh_exponent))
                .max()
                .unwrap_or(0);
            let query_bits =
                point_bits(&query, exponent).max(mesh_bits + (mesh_exponent - exponent));
            // In mesh units an edge uses at most m+1 magnitude bits and a dot
            // product of two edges at most 2m+4. In query units a barycentric
            // numerator uses at most q+3m+9. Interpolation and the on-surface
            // check both fit in q+4m+12 magnitude bits, including additions.
            let required_bits = query_bits + 4 * mesh_bits + 12;
            // Leave headroom for scaling the rounded fixed-width ratio to world units.
            let normal_scale = (-512..=512).contains(&exponent);
            let coordinates = match (required_bits, normal_scale) {
                (..=63, true) => {
                    let (n, d) = project::<i64>(query, vertices, exponent, mesh_exponent);
                    Coordinates::Compact(n.map(i128::from), i128::from(d))
                }
                (..=127, true) => {
                    let (n, d) = project::<i128>(query, vertices, exponent, mesh_exponent);
                    Coordinates::Compact(n, d)
                }
                _ => {
                    // A mesh coordinate of m bits needs at most 2m+3 bits in the
                    // cross product of two edges, including their differences.
                    let plane = if mesh_bits <= 62 && projects_inside_face(*position, triangle) {
                        project_onto_plane(query, vertices, exponent, mesh_exponent, query_bits)
                    } else {
                        None
                    };
                    let (n, d) = plane.unwrap_or_else(|| {
                        project::<BigInt>(query, vertices, exponent, mesh_exponent)
                    });
                    Coordinates::Wide(n, d)
                }
            };
            Self {
                coordinates,
                exponent,
                query: *position,
                distance_squared: OnceCell::new(),
            }
        }

        fn distance_squared(&self) -> &BigRational {
            self.distance_squared.get_or_init(|| {
                let (offset, denominator_squared) = match &self.coordinates {
                    Coordinates::Compact(n, d) => {
                        let query = integer_point::<i128>(decode_point(self.query), self.exponent);
                        let d_big = BigInt::from(*d);
                        (
                            std::array::from_fn(|i| BigInt::from(query[i] * d - n[i])),
                            &d_big * &d_big,
                        )
                    }
                    Coordinates::Wide(n, d) => {
                        let query =
                            integer_point::<BigInt>(decode_point(self.query), self.exponent);
                        (std::array::from_fn(|i| &query[i] * d - &n[i]), d * d)
                    }
                };
                scaled_ratio(
                    dot(&offset, &offset),
                    denominator_squared,
                    2 * self.exponent,
                )
            })
        }

        pub(crate) fn is_closer_than(&self, other: &Self) -> bool {
            let a = self.distance_squared();
            let b = other.distance_squared();
            a.numer() * b.denom() < b.numer() * a.denom()
        }

        pub(super) fn is_on_surface(&self) -> bool {
            if let Coordinates::Compact(n, d) = &self.coordinates {
                let query = integer_point::<i128>(decode_point(self.query), self.exponent);
                return (0..3).all(|i| query[i] * d == n[i]);
            }
            self.distance_squared().is_zero()
        }

        pub(crate) fn into_point(self) -> Vec3 {
            // A query exactly on the surface retains the signs of its zero
            // coordinates, which the integer representation cannot distinguish.
            let bits = self.query.to_array().map(f64::to_bits);
            if bits.contains(&(-0.0f64).to_bits()) && self.is_on_surface() {
                return self.query;
            }
            Vec3::from_array(match self.coordinates {
                Coordinates::Compact(n, d) => {
                    // The exponent guard keeps every nonzero i128 ratio normal
                    // after scaling, so the division supplies the only rounding.
                    let unit = 2.0f64.powi(i32::from(self.exponent));
                    n.map(|x| {
                        const EXACT_INTEGER_LIMIT: i128 = 1 << f64::MANTISSA_DIGITS;
                        if x.abs() <= EXACT_INTEGER_LIMIT && d <= EXACT_INTEGER_LIMIT {
                            return (x as i64 as f64 / d as i64 as f64) * unit;
                        }
                        Ratio::new_raw(x, d)
                            .to_f64()
                            .expect("compact projection has a positive denominator")
                            * unit
                    })
                }
                Coordinates::Wide(n, d) => n.map(|x| {
                    scaled_ratio(x, d.clone(), self.exponent)
                        .to_f64()
                        .expect("projected coordinates lie within the finite mesh bounds")
                }),
            })
        }
    }

    // Strip the zero bits implicit in widening an f32 mesh coordinate to f64.
    // Zero is divisible by every binary unit and can use the largest finite
    // coordinate exponent as its sentinel.
    fn decode_point(point: Vec3) -> DecodedPoint {
        point.to_array().map(|x| {
            if x == 0.0 {
                return (0, f64::MAX_EXP as i16 - 1);
            }
            let (mantissa, exponent, sign) = x.integer_decode();
            let zeros = mantissa.trailing_zeros();
            (
                i64::from(sign) * (mantissa >> zeros) as i64,
                exponent + zeros as i16,
            )
        })
    }

    fn point_bits(coords: &DecodedPoint, exponent: i16) -> i16 {
        coords
            .iter()
            .filter(|(m, _)| *m != 0)
            .map(|(m, e)| (64 - m.unsigned_abs().leading_zeros()) as i16 + e - exponent)
            .max()
            .unwrap_or(0)
    }

    fn integer_point<T>(coords: DecodedPoint, exponent: i16) -> Point<T>
    where
        T: From<i64> + Shl<usize, Output = T>,
    {
        coords.map(|(mantissa, e)| {
            if mantissa == 0 {
                T::from(0)
            } else {
                T::from(mantissa) << (e - exponent) as usize
            }
        })
    }

    // Ordering and conversion to f64 work directly on unreduced ratios with
    // positive denominators. Both can skip the cost of computing a GCD.
    fn scaled_ratio(numerator: BigInt, denominator: BigInt, exponent: i16) -> BigRational {
        if exponent >= 0 {
            BigRational::new_raw(numerator << exponent as usize, denominator)
        } else {
            BigRational::new_raw(numerator, denominator << (-exponent) as usize)
        }
    }

    fn difference<T>(a: &Point<T>, b: &Point<T>) -> Point<T>
    where
        for<'a> &'a T: RefNum<T>,
    {
        std::array::from_fn(|i| &a[i] - &b[i])
    }

    fn dot<T: Sum>(a: &Point<T>, b: &Point<T>) -> T
    where
        for<'a> &'a T: RefNum<T>,
    {
        a.iter().zip(b).map(|(a, b)| a * b).sum()
    }

    // The signed side of an edge is the same for the query and its orthogonal
    // projection. A strict sign on all three edges certifies an interior point.
    fn projects_inside_face(query: Vec3, [a, b, c]: [Vec3; 3]) -> bool {
        // With f32 mesh vertices, this range also keeps the degree-four
        // products and their error bounds normal, except for exact zeros.
        if !query
            .to_array()
            .iter()
            .all(|&x| x == 0.0 || (2.0f64.powi(-128)..=2.0f64.powi(128)).contains(&x.abs()))
        {
            return false;
        }
        let ab = b - a;
        let bc = c - b;
        let ca = a - c;
        let normal = ab.cross(-ca);
        let extent = ab.abs().max(bc.abs()).max(ca.abs()).max_element();
        // Each side expands into 12 signed products of three edge components
        // and one query offset. Allow for rounding the differences, both
        // cross products, and the dot product even under cancellation.
        let error_scale = 1024.0 * f64::EPSILON * extent * extent * extent;
        [(ab, query - a), (bc, query - b), (ca, query - c)]
            .into_iter()
            .all(|(edge, offset)| {
                edge.cross(offset).dot(normal) > error_scale * offset.abs().max_element()
            })
    }

    // The caller certified face membership and the width of the mesh normal.
    // Project q to q - normal * dot(normal, q-a) / dot(normal, normal).
    fn project_onto_plane(
        query: DecodedPoint,
        vertices: [DecodedPoint; 3],
        exponent: i16,
        mesh_exponent: i16,
        query_bits: i16,
    ) -> Option<(Point<BigInt>, BigInt)> {
        let [a, b, c] = vertices.map(|p| integer_point::<i128>(p, mesh_exponent));
        let [x, y, z] = difference(&b, &a);
        let [u, v, w] = difference(&c, &a);
        let normal = [y * w - z * v, z * u - x * w, x * v - y * u];
        let normal_bits = normal
            .into_iter()
            .map(|x| 128 - x.unsigned_abs().leading_zeros() as i16)
            .max()?;
        // Each dot product sums three products. Subtracting a vertex from
        // the query costs one more magnitude bit.
        if 2 * normal_bits + 2 > 127 || query_bits + normal_bits + 3 > 127 {
            return None;
        }
        let query = integer_point::<i128>(query, exponent);
        let shift = (mesh_exponent - exponent) as usize;
        let offset = std::array::from_fn(|i| query[i] - (a[i] << shift));
        let denominator = BigInt::from(dot(&normal, &normal));
        let height = BigInt::from(dot(&normal, &offset));
        let numerators = std::array::from_fn(|i| {
            BigInt::from(query[i]) * &denominator - BigInt::from(normal[i]) * &height
        });
        Some((numerators, denominator))
    }

    fn interpolate<T: Num>(
        start: &Point<T>,
        edge: &Point<T>,
        along: &T,
        length_squared: T,
    ) -> (Point<T>, T)
    where
        for<'a> &'a T: RefNum<T>,
    {
        (
            std::array::from_fn(|i| &start[i] * &length_squared + &edge[i] * along),
            length_squared,
        )
    }

    fn project<T>(
        query: DecodedPoint,
        vertices: [DecodedPoint; 3],
        exponent: i16,
        mesh_exponent: i16,
    ) -> (Point<T>, T)
    where
        T: From<i64> + Num + Ord + Sum + Shl<usize, Output = T>,
        for<'a> &'a T: RefNum<T> + Shl<usize, Output = T>,
    {
        let [a, b, c] = vertices.map(|p| integer_point::<T>(p, mesh_exponent));
        let point = integer_point::<T>(query, exponent);
        let mesh_shift = (mesh_exponent - exponent) as usize;
        let ab = difference(&b, &a);
        let ac = difference(&c, &a);
        let bc = difference(&c, &b);
        // Keep edge products and their determinant in the coarser mesh unit.
        // Along-edge distances and returned point numerators use the finer
        // query unit, which has 2^mesh_shift steps per mesh unit.
        let [a, b, c] = [a, b, c].map(|v| v.map(|x| x << mesh_shift));
        let ap = difference(&point, &a);
        let ab2 = dot(&ab, &ab);
        let ac2 = dot(&ac, &ac);
        let bc2 = dot(&bc, &bc);
        let ab_ac = dot(&ab, &ac);
        let along_ab = dot(&ap, &ab);
        let along_ac = dot(&ap, &ac);
        let along_bc = &along_ac - &along_ab + ((&ab2 - &ab_ac) << mesh_shift);
        let ab_end = &ab2 << mesh_shift;
        let ac_end = &ac2 << mesh_shift;
        let bc_end = &bc2 << mesh_shift;
        let zero = T::zero();

        // Each vertex owns the intersection of the two half-spaces beyond
        // its incident edge endpoints. This includes a fully collapsed triangle.
        if along_ab <= zero && along_ac <= zero {
            return (a, T::one());
        }
        if along_ab >= ab_end && along_bc <= zero {
            return (b, T::one());
        }
        if along_ac >= ac_end && along_bc >= bc_end {
            return (c, T::one());
        }

        // For collinear vertices the remaining projection lies on the longest edge.
        let determinant = &ab2 * &ac2 - &ab_ac * &ab_ac;
        if determinant.is_zero() {
            if ab2 >= ac2 && ab2 >= bc2 {
                return interpolate(&a, &ab, &along_ab, ab2);
            } else if ac2 >= bc2 {
                return interpolate(&a, &ac, &along_ac, ac2);
            } else {
                return interpolate(&b, &bc, &along_bc, bc2);
            }
        }

        // A nonpositive barycentric coordinate puts the projection across an
        // edge. Its parameter must also lie between the endpoints.
        let c_num = &ab2 * &along_ac - &ab_ac * &along_ab;
        if c_num <= zero && along_ab >= zero && along_ab <= ab_end {
            return interpolate(&a, &ab, &along_ab, ab2);
        }
        let b_num = &ac2 * &along_ab - &ab_ac * &along_ac;
        if b_num <= zero && along_ac >= zero && along_ac <= ac_end {
            return interpolate(&a, &ac, &along_ac, ac2);
        }
        if &b_num + &c_num >= &determinant << mesh_shift && along_bc >= zero && along_bc <= bc_end {
            return interpolate(&b, &bc, &along_bc, bc2);
        }

        (
            std::array::from_fn(|i| &a[i] * &determinant + &ab[i] * &b_num + &ac[i] * &c_num),
            determinant,
        )
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn assert_matches_bigint(actual: SurfaceProjection, face: [Vec3; 3]) {
            let vertices = face.map(decode_point);
            let mesh_exponent = vertices.iter().flatten().map(|&(_, e)| e).min().unwrap();
            let (n, d) = project::<BigInt>(
                decode_point(actual.query),
                vertices,
                actual.exponent,
                mesh_exponent,
            );
            let reference = SurfaceProjection {
                coordinates: Coordinates::Wide(n, d),
                exponent: actual.exponent,
                query: actual.query,
                distance_squared: OnceCell::new(),
            };
            assert_eq!(actual.distance_squared(), reference.distance_squared());
            assert_eq!(
                actual.into_point().to_array().map(f64::to_bits),
                reference.into_point().to_array().map(f64::to_bits)
            );
        }

        #[test]
        fn fixed_width_projection_agrees_with_bigint_at_its_bit_limit() {
            // The odd x coordinate makes the mesh unit 1 and the mesh width
            // 12 bits. One extra fractional query bit crosses the i128 bound.
            let face = [Vec3::ZERO, Vec3::new(4095.0, 1.0, 0.0), Vec3::Z * 2048.0];
            for exponent in [-55, -56] {
                let query = Vec3::new(1.0, 2.0f64.powi(exponent), 1.0);
                let actual = SurfaceProjection::on_triangle(&query, face);
                assert_eq!(
                    matches!(actual.coordinates, Coordinates::Compact(..)),
                    exponent == -55
                );
                assert_matches_bigint(actual, face);
            }
        }

        #[test]
        fn certifies_interior_projections_on_a_fractional_mesh() {
            let face = [
                [1.125_f32, 2.0, 3.0],
                [4.0, 1.234567, 2.0],
                [5.0, 6.0, 4.345678],
            ]
            .map(|p| Vec3::from_array(p.map(f64::from)));
            let [a, b, c] = face;
            for (query, interior) in [
                ((a + b + c) / 3.0 + Vec3::new(0.01, 0.05, 0.03), true),
                ((b + c) * 0.5, false),
                (a - (c - a) * 0.001, false),
            ] {
                assert_eq!(projects_inside_face(query, face), interior);
                assert_matches_bigint(SurfaceProjection::on_triangle(&query, face), face);
            }
        }
    }
}

pub(crate) fn is_vector_in_polygon(
    vector: &Vec3,
    polygon: &PolygonInput,
    vertices: &[Vec3],
) -> bool {
    let mut lowest = f64::INFINITY;
    let mut highest = f64::NEG_INFINITY;
    let mut poly_vertices = [Vec3::ZERO; 3];

    for (i, vid) in polygon.vertex_indices.iter().enumerate() {
        let v = vertices[*vid];
        lowest = lowest.min(v.y);
        highest = highest.max(v.y);
        poly_vertices[i] = v;
    }

    vector.y < highest + 0.5
        && vector.y > lowest - 0.5
        && is_point_in_triangle(
            poly_vertices[0],
            poly_vertices[1],
            poly_vertices[2],
            *vector,
        )
}

pub(crate) fn distance_sq_segment_to_segment(
    p1: Vec3,
    q1: Vec3,
    p2: Vec3,
    q2: Vec3,
) -> (f64, Vec3, Vec3) {
    let epsilon = 1e-8 * 1e-8;
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let mut s;
    let mut t;

    if a <= epsilon && e <= epsilon {
        let c1 = p1;
        let c2 = p2;
        return (c1.distance_squared(c2), c1, c2);
    }

    if a <= epsilon {
        s = 0.0;
        t = clamp(f / e, 0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= epsilon {
            t = 0.0;
            s = clamp(-c / a, 0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            if denom != 0.0 {
                s = clamp((b * f - c * e) / denom, 0.0, 1.0);
            } else {
                s = 0.0;
            }
            t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = clamp(-c / a, 0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }

    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1.distance_squared(c2), c1, c2)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn closest_point_on_triangle(point: &Vec3, a: &Vec3, b: &Vec3, c: &Vec3) -> Vec3 {
        SurfaceProjection::on_triangle(point, [*a, *b, *c]).into_point()
    }

    fn is_closer_triangle_exact(query: &Vec3, candidate: [Vec3; 3], current: [Vec3; 3]) -> bool {
        SurfaceProjection::on_triangle(query, candidate)
            .is_closer_than(&SurfaceProjection::on_triangle(query, current))
    }

    #[test]
    fn certifies_a_query_on_a_sloped_face_before_comparing_candidates() {
        let triangle = [
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 1.0),
        ];
        let query = Vec3::new(0.25, 0.5, 0.25);
        assert_eq!(
            SurfaceCandidate::new(query, triangle, query).box_point,
            Some(query)
        );

        // A one-ULP displacement stays inside the same box but leaves the face.
        let above = Vec3::new(query.x, query.y.next_up(), query.z);
        assert_eq!(
            SurfaceCandidate::new(above, triangle, above).box_point,
            None
        );
    }

    #[test]
    fn projects_onto_face_edge_and_vertex_in_three_dimensions() {
        let a = Vec3::new(2.0, 0.0, 0.0);
        let b = Vec3::new(2.0, 4.0, 0.0);
        let c = Vec3::new(2.0, 0.0, 4.0);
        for (query, expected) in [
            (Vec3::new(-6.0, 1.0, 2.0), Vec3::new(2.0, 1.0, 2.0)),
            (Vec3::new(1e15, 3.0, 3.0), Vec3::new(2.0, 2.0, 2.0)),
            (Vec3::new(2.0, -1.0, 6.0), c),
        ] {
            assert_eq!(closest_point_on_triangle(&query, &a, &b, &c), expected);
            assert_eq!(closest_point_on_triangle(&query, &a, &c, &b), expected);
        }
    }

    #[test]
    fn projects_onto_collapsed_triangles() {
        let a = Vec3::ZERO;
        let b = Vec3::new(1.0, 1.0, 1.0);
        let c = Vec3::new(4.0, 4.0, 4.0);
        let query = Vec3::new(2.0, 3.0, 1.0);
        let expected = Vec3::splat(2.0);
        assert_eq!(closest_point_on_triangle(&query, &b, &c, &a), expected);
        assert_eq!(closest_point_on_triangle(&query, &a, &a, &c), expected);
        assert_eq!(closest_point_on_triangle(&query, &b, &b, &b), b);
    }

    #[test]
    fn mixed_scale_triangles_preserve_surface_points_in_every_order() {
        for (triangle, query) in [
            (
                [
                    Vec3::new(1.0, 1.0, 0.0) * 2_f64.powi(55),
                    Vec3::ZERO,
                    Vec3::new(1.0, -1.0, 0.0) * 2_f64.powi(55),
                ],
                Vec3::X,
            ),
            (
                [Vec3::new(1e8, 1e8, 0.0), Vec3::ZERO, Vec3::X],
                Vec3::new(1.0, 0.5, 0.0),
            ),
            (
                [Vec3::splat(2_f64.powi(60)), Vec3::ZERO, Vec3::Y],
                Vec3::new(0.0, 0.5, 0.0),
            ),
            (
                [Vec3::X * 2_f64.powi(55), Vec3::X, Vec3::new(1.0, 2.0, 0.0)],
                Vec3::X,
            ),
        ] {
            for i in 0..3 {
                let [a, b, c] = [triangle[i], triangle[(i + 1) % 3], triangle[(i + 2) % 3]];
                assert_eq!(closest_point_on_triangle(&query, &a, &b, &c), query);
                assert_eq!(closest_point_on_triangle(&query, &a, &c, &b), query);
            }
        }
    }

    #[test]
    fn distant_queries_project_to_the_interior_of_tilted_faces() {
        for (a, b, c, normal) in [
            (
                Vec3::ONE,
                Vec3::new(-1.0, 1.0, 0.0),
                Vec3::new(0.0, -2.0, -1.0),
                Vec3::new(-1.0, -1.0, 2.0),
            ),
            (
                Vec3::new(0.0, -1.0, -1.0),
                Vec3::new(-2.0, 0.0, 2.0),
                Vec3::new(2.0, 1.0, -1.0),
                Vec3::new(-1.0, 1.0, -1.0),
            ),
        ] {
            let query = normal * 2_f64.powi(60);
            assert_eq!(closest_point_on_triangle(&query, &a, &b, &c), Vec3::ZERO);
        }
    }

    #[test]
    fn distant_query_perpendicular_to_an_edge_selects_the_nearest_endpoint() {
        let a = Vec3::ZERO;
        let b = Vec3::new(3.0, 1.0, 1.0);
        let c = Vec3::Z;
        let query = Vec3::new(1.0, -1.0, -2.0) * 2_f64.powi(60);
        assert_eq!(closest_point_on_triangle(&query, &a, &b, &c), a);
    }

    #[test]
    fn retains_in_plane_coordinates_for_distant_queries() {
        let query = Vec3::new(2.0, 3.0, f64::MAX);
        let a = Vec3::ZERO;
        let b = Vec3::X * 10.0;
        let c = Vec3::Y * 10.0;
        let closest = closest_point_on_triangle(&query, &a, &b, &c);
        assert!(closest.distance(Vec3::new(2.0, 3.0, 0.0)) < 1e-14);
        assert!(is_closer_triangle_exact(&query, [closest; 3], [a; 3]));
        assert!(!is_closer_triangle_exact(&query, [a; 3], [closest; 3]));
    }

    #[test]
    fn compares_distant_surface_points_across_a_diagonal() {
        let a = Vec3::ZERO;
        let b = Vec3::new(2.0, 2.0, -2.0);
        for distance in [1e20, f64::MAX] {
            let query = Vec3::new(distance, 3.0, distance);
            // The query is in the bisector plane. Moving one unit in y breaks the tie.
            assert!(!is_closer_triangle_exact(&query, [a; 3], [b; 3]));
            assert!(!is_closer_triangle_exact(&query, [b; 3], [a; 3]));
            let query = Vec3::new(query.x, 2.0, query.z);
            assert!(is_closer_triangle_exact(&query, [a; 3], [b; 3]));
            assert!(!is_closer_triangle_exact(&query, [b; 3], [a; 3]));
        }
    }
}
