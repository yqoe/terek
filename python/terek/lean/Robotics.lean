import Mathlib.Analysis.SpecialFunctions.Trigonometric.Basic
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring
import Mathlib.Tactic.NormNum

/- Terek's ideal-source kinematics. All coordinates are real and in SI units. -/
noncomputable section
namespace Terek
open Real

structure Point where
  x : ℝ
  y : ℝ
  z : ℝ

def sqDist (p q : Point) : ℝ :=
  (p.x - q.x)^2 + (p.y - q.y)^2 + (p.z - q.z)^2

def distance (p q : Point) : ℝ := √(sqDist p q)

structure Rigid where
  move : Point → Point
  preserves : ∀ p q, sqDist (move p) (move q) = sqDist p q

instance : Inhabited Rigid := ⟨⟨id, fun _ _ => rfl⟩⟩

theorem rigid_distance (f : Rigid) (p q : Point) :
    distance (f.move p) (f.move q) = distance p q := by
  unfold distance
  rw [f.preserves]

def origin : Point := ⟨0, 0, 0⟩
def down (a : ℝ) : Point := ⟨0, 0, -a⟩
def translate (v p : Point) : Point := ⟨v.x+p.x, v.y+p.y, v.z+p.z⟩

def translation (v : Point) : Rigid where
  move := translate v
  preserves := by
    intro p q
    simp only [sqDist, translate]
    ring

def rotY (h : ℝ) (p : Point) : Point :=
  ⟨cos h * p.x + sin h * p.z, p.y, -sin h * p.x + cos h * p.z⟩

def reflectY (flip : Bool) (p : Point) : Point :=
  ⟨p.x, if flip then -p.y else p.y, p.z⟩

theorem reflect_distance (flip : Bool) (p q : Point) :
    distance (reflectY flip p) (reflectY flip q) = distance p q := by
  cases flip <;> simp [distance, sqDist, reflectY]
  congr 1
  ring

theorem rotate_distance (h : ℝ) (p q : Point) :
    distance (rotY h p) (rotY h q) = distance p q := by
  unfold distance
  congr 1
  simp only [sqDist, rotY]
  calc
    _ = (sin h ^ 2 + cos h ^ 2) * ((p.x-q.x)^2 + (p.z-q.z)^2) + (p.y-q.y)^2 := by ring
    _ = _ := by rw [sin_sq_add_cos_sq]; ring

-- A hip rotation, a local translation to the knee, a knee rotation and the site offset.
def legDistance (f : Rigid) (flip : Bool) (a b h k : ℝ) : ℝ :=
  distance (f.move (reflectY flip (rotY h origin)))
    (f.move (reflectY flip (rotY h (translate (down a) (rotY k (down b))))))

theorem two_link (f : Rigid) (flip : Bool) (a b h k : ℝ) :
    legDistance f flip a b h k = √(a^2 + b^2 + 2*a*b*cos k) := by
  unfold legDistance
  rw [rigid_distance, reflect_distance, rotate_distance]
  unfold distance
  congr 1
  simp only [sqDist, translate, down, rotY, origin]
  calc
    _ = a^2 + b^2 * (sin k ^ 2 + cos k ^ 2) + 2*a*b*cos k := by ring
    _ = _ := by rw [sin_sq_add_cos_sq]; ring

theorem cos_bound (k t : ℝ) (lo : -t ≤ k) (hi : k ≤ t) (top : t ≤ π) :
    cos t ≤ cos k := by
  rw [← cos_abs k]
  exact cos_le_cos_of_nonneg_of_le_pi (abs_nonneg k) top (abs_le.mpr ⟨lo, hi⟩)

theorem cos120 : cos (2 * π / 3) = -(1 / 2 : ℝ) := by
  rw [show 2 * π / 3 = π - π / 3 by ring, cos_pi_sub, cos_pi_div_three]

theorem reach (a b k c m : ℝ) (ha : 0 ≤ a) (hb : 0 ≤ b)
    (hc : c ≤ cos k) (bound : m^2 ≤ a^2 + b^2 + 2*a*b*c) :
    m ≤ √(a^2 + b^2 + 2*a*b*cos k) :=
  le_sqrt_of_sq_le (bound.trans (add_le_add_right
    (mul_le_mul_of_nonneg_left hc (mul_nonneg (mul_nonneg (by norm_num) ha) hb)) _))

theorem strict_reach (a b k c m : ℝ) (ha : 0 ≤ a) (hb : 0 ≤ b)
    (hc : c ≤ cos k) (bound : m^2 < a^2 + b^2 + 2*a*b*c) :
    m < √(a^2 + b^2 + 2*a*b*cos k) := by
  have h := bound.trans_le (add_le_add_right
    (mul_le_mul_of_nonneg_left hc (mul_nonneg (mul_nonneg (by norm_num) ha) hb)) _)
  by_cases hm : 0 ≤ m
  · exact (lt_sqrt hm).mpr h
  · exact lt_of_lt_of_le (lt_of_not_ge hm) (sqrt_nonneg _)

def sphereGap (p q : Point) (r s : ℝ) := distance p q - r - s

theorem sphere_clearance (p q : Point) (r s m : ℝ)
    (bound : (m+r+s)^2 ≤ sqDist p q) : m ≤ sphereGap p q r s := by
  unfold sphereGap distance
  linarith [le_sqrt_of_sq_le bound]

theorem sphere_collision (p q : Point) (r s : ℝ) (hr : 0 ≤ r+s)
    (overlap : sqDist p q ≤ (r+s)^2) : sphereGap p q r s ≤ 0 := by
  unfold sphereGap distance
  linarith [(sqrt_le_left hr).mpr overlap]

-- A slide along a signed unit axis, with a common rigid parent frame.
def slideGap (f : Rigid) (x y direction q r s : ℝ) :=
  sphereGap (f.move ⟨x + direction*q, 0, 0⟩) (f.move ⟨y, 0, 0⟩) r s

theorem slide_gap (f : Rigid) (x y direction q r s : ℝ) :
    slideGap f x y direction q r s = |x + direction*q - y| - r - s := by
  unfold slideGap sphereGap
  rw [rigid_distance]
  simp [distance, sqDist, sqrt_sq_eq_abs]

end Terek
end
