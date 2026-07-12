Progress map
Milestone	Status	What's done / left
M0 — Toolchain & skeleton	✅ Done	CMake build, hand-written Vec3, templated RK4, CSV → matplotlib
M1 — 3DOF kinematics	✅ Done	Generic RK4, ballistic+drag+atmosphere, weaving target, two-body Engagement
M2 — Guidance laws	✅ Done	Proportional Navigation, Augmented PN, miss-distance calc, N-sweep study
M3 — Realism	🟡 ~60%	✅ autopilot lag, ✅ g-limit/saturation — ❌ seeker field-of-view/gimbal limits, ❌ measurement noise
M4 — Kalman filter	⬜ Not started	Estimate target state from noisy measurements (the "stop cheating" milestone)
M5 — Monte Carlo	⬜ Not started	1000-run hit-probability envelope, threading
M6 — IR seeker image generator	⬜ Not started	The big differentiator — camera model, PSF, sensor noise, centroid-in-the-loop
M7 — Stretch	⬜ Not started	OpenGL viz, unit tests, CI
You're a bit ahead in some ways

Step 1: CMakeLists.txt
Create this file at ~/intercept-sim/CMakeLists.txt (e.g. nano CMakeLists.txt):


cmake_minimum_required(VERSION 3.22)
project(intercept_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(sim src/main.cpp)

target_compile_options(sim PRIVATE -Wall -Wextra -O2)
What each line means:

cmake_minimum_required — refuses to run with an older CMake than you tested against. Put your actual version, don't copy random low numbers from tutorials.
project(intercept_sim CXX) — names the project and says "C++ only" (CXX), so CMake doesn't waste time looking for a C compiler.
CMAKE_CXX_STANDARD 17 + REQUIRED ON — compile everything as C++17, and fail rather than silently fall back to an older standard. Without REQUIRED, CMake treats it as a suggestion.
add_executable(sim src/main.cpp) — "build a program called sim from this list of source files." When we add more .cpp files later, they get appended to this list. This is the core command; everything else is configuration around it.
target_compile_options(... PRIVATE ...) — flags for this target only. -Wall -Wextra turns on the warnings that catch real bugs (uninitialized variables, sign mix-ups — think of it as the compiler doing free code review). -O2 is standard optimization; it matters for us because RK4 loops millions of times. PRIVATE means "these flags apply when building sim itself, not to anything that links against it" — irrelevant for one executable, but the habit prevents flag leakage when you have libraries later.
Step 2: a minimal src/main.cpp to prove the pipeline

#include <iostream>

int main() {
    std::cout << "intercept-sim: toolchain OK\n";
    return 0;
}
Step 3: configure and build

cd ~/intercept-sim
cmake -B build          # "configure": reads CMakeLists.txt, generates Makefiles into build/
cmake --build build     # "build": actually compiles
./build/sim             # run it
Two-phase model to internalize: configure (CMake generates a build system into build/, only re-run when CMakeLists.txt changes) vs build (compiles, run after every code edit). Keeping everything in build/ means your source tree stays clean — add build/ to a .gitignore.

Run those three and paste the output. If you see intercept-sim: toolchain OK, the next step is the fun one: writing vec3.hpp — your own 3D vector class with operator overloading, which is the C++ idiom lesson (const-correctness, pass-by-reference, header-only code) disguised as math you already know.

Step 4: src/vec3.hpp (the part I give you)

#pragma once

#include <cmath>

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;

    // Member operator: modifies this vector in place, returns itself
    Vec3& operator+=(const Vec3& o) {
        x += o.x; y += o.y; z += o.z;
        return *this;
    }

    double norm() const {
        return std::sqrt(x * x + y * y + z * z);
    }
};

// Free-function operators: take two values, return a new one
inline Vec3 operator+(Vec3 a, const Vec3& b) {
    a += b;
    return a;
}

inline Vec3 operator*(double s, const Vec3& v) {
    return {s * v.x, s * v.y, s * v.z};
}
What's going on, line by line:

#pragma once — this header will get #included by many files (integrator, guidance, seeker…). Without a guard, the compiler would see struct Vec3 defined twice and error. This line means "only process this file once per compilation."
struct vs class — identical in C++ except struct members are public by default. For a plain math value with no invariants to protect, public x, y, z is idiomatic; getters/setters here would be noise.
double x = 0.0 — default member initializers, so Vec3 v; is zero, never garbage. Uninitialized memory is C++ bug source #1. And always double, not float: at interception, positions are ~10⁵ m and miss distances ~10⁻¹ m — float's 7 significant digits would eat your answer.
const Vec3& o — pass by const reference: no copy is made (&), and the function promises not to modify the argument (const). The default habit for anything bigger than a built-in type.
double norm() const — the trailing const promises "calling this doesn't modify the vector." Then it's callable on vectors you received as const Vec3&. Rule: every member function that doesn't modify state gets const. This is const-correctness, and it's contagious — forget it in one place and the compiler complains three files away.
operator+ as a free function taking Vec3 a by value — the copy is deliberate: we modify the copy via += and return it. Implementing + in terms of += means the actual math lives in exactly one place.
inline — the function body lives in a header included by many .cpp files; inline tells the linker "you'll see this definition several times, that's fine, they're identical." Forget it and you get "multiple definition" link errors. (Member functions defined inside the struct are implicitly inline — that's why += and norm don't need it.)
{s * v.x, ...} — builds and returns a Vec3 directly; the return type makes it unambiguous.
Step 5: your part
Add these, following the patterns above:

operator-= and operator- (mirror += / +)
operator*(const Vec3& v, double s) — so both 2.0 * v and v * 2.0 work (one line: reuse the other *)
operator/(const Vec3& v, double s)
double dot(const Vec3& a, const Vec3& b) — free function
Vec3 cross(const Vec3& a, const Vec3& b) — free function; you know the formula
Trap to dodge in #2: don't re-type the multiplication — call the existing operator. If the two ever disagree, you'll chase a "physics bug" that's actually a typo.

Step 6: test it
Replace main.cpp with a quick check using values you can verify mentally:


#include <iostream>
#include "vec3.hpp"

int main() {
    Vec3 a{1, 2, 3};
    Vec3 b{4, 5, 6};

    Vec3 c = a + 2.0 * b;
    std::cout << "a + 2b      = " << c.x << " " << c.y << " " << c.z << "\n";
    std::cout << "dot(a,b)    = " << dot(a, b) << "\n";      // expect 32
    Vec3 d = cross(a, b);
    std::cout << "cross(a,b)  = " << d.x << " " << d.y << " " << d.z << "\n";  // expect -3 6 -3
    std::cout << "norm(a)     = " << a.norm() << "\n";        // expect 3.74166
}
Then cmake --build build && ./build/sim — no reconfigure needed since CMakeLists.txt didn't change (the header is found because it sits next to main.cpp).

Paste your vec3.hpp additions and the output. If the compiler yells at you, paste the first error only — C++ errors cascade, and everything after the first is usually noise. Once the numbers check out, we write the RK4 integrator and drop a projectile — end of M0.

how I add step 5
You edit the same file, src/vec3.hpp (nano src/vec3.hpp). Each addition goes in one of two places: member operators go inside the struct { ... } braces, next to operator+=; free functions go below the struct, next to operator+. Here's the skeleton with the math left blank for you:


#pragma once

#include <cmath>

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;

    Vec3& operator+=(const Vec3& o) {
        x += o.x; y += o.y; z += o.z;
        return *this;
    }

    // (1) ADD HERE: operator-= — copy the operator+= above, flip + to -
    Vec3& operator-=(const Vec3& o) {
        // ... three statements like above, then:
        return *this;
    }

    double norm() const {
        return std::sqrt(x * x + y * y + z * z);
    }
};

inline Vec3 operator+(Vec3 a, const Vec3& b) {
    a += b;
    return a;
}

// (1) ADD HERE: operator- — copy operator+ above, use -= instead
inline Vec3 operator-(Vec3 a, const Vec3& b) {
    // two lines, same pattern
}

inline Vec3 operator*(double s, const Vec3& v) {
    return {s * v.x, s * v.y, s * v.z};
}

// (2) ADD HERE: v * s in terms of s * v — one line in the body:
inline Vec3 operator*(const Vec3& v, double s) {
    return /* call the operator above by just writing s * v */;
}

// (3) ADD HERE: division = multiplication by 1/s
inline Vec3 operator/(const Vec3& v, double s) {
    return /* reuse * again */;
}

// (4) ADD HERE: dot product — takes two vectors, returns a double
inline double dot(const Vec3& a, const Vec3& b) {
    return /* the formula you know */;
}

// (5) ADD HERE: cross product — returns a Vec3, use the {_, _, _} style
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return { /* x component */,
             /* y component */,
             /* z component */ };
}
Three things to notice while filling it in:

(2) is the C++ "aha": two functions can share the name operator* as long as the parameter types differ — that's overloading. The compiler picks double, Vec3 or Vec3, double by looking at your call. And the body is literally return s * v; — that's you calling the first overload, not recursion, because the argument order differs.
(4) and (5) are plain functions, not operators — C++ has no dot/cross symbol, so we just name them. They're free functions (outside the struct) because they don't privilege either argument; dot(a, b) reads more like math than a.dot(b).
Everything at file scope gets inline (header rule from last step); the ones inside the struct don't need it.
Fill in the blanks, then rebuild and run:


cmake --build build && ./build/sim
Check against the expected values in the main.cpp comments: dot = 32, cross = -3 6 -3, norm = 3.74166. Cross product is the one worth double-checking by hand — a sign error there would silently corrupt guidance math three milestones from now.

baker@Bakr-PC:~/intercept-sim$ cmake --build build     # "build": actually compiles
[ 50%] Building CXX object CMakeFiles/sim.dir/src/main.cpp.o
[100%] Linking CXX executable sim
[100%] Built target sim
baker@Bakr-PC:~/intercept-sim$ ./build/sim             # run it
intercept-sim: toolchain OK
baker@Bakr-PC:~/intercept-sim$ cd src/
baker@Bakr-PC:~/intercept-sim/src$ ls
main.cpp
baker@Bakr-PC:~/intercept-sim/src$ nano vec3.hpp
baker@Bakr-PC:~/intercept-sim/src$ nano vec3.hpp
baker@Bakr-PC:~/intercept-sim/src$ ls
main.cpp  vec3.hpp
baker@Bakr-PC:~/intercept-sim/src$ nano main.cpp
baker@Bakr-PC:~/intercept-sim/src$ cd ..
baker@Bakr-PC:~/intercept-sim$ ls
CMakeLists.txt  ROADMAP.md  build  scripts  src  steps.md
baker@Bakr-PC:~/intercept-sim$ cmake --build build && ./build/sim
Consolidate compiler generated dependencies of target sim
[ 50%] Building CXX object CMakeFiles/sim.dir/src/main.cpp.o
In file included from /home/baker/intercept-sim/src/main.cpp:2:
/home/baker/intercept-sim/src/vec3.hpp: In function ‘Vec3 operator-(Vec3, const Vec3&)’:
/home/baker/intercept-sim/src/vec3.hpp:31:1: warning: no return statement in function returning non-void [-Wreturn-type]
   31 | }
      | ^
/home/baker/intercept-sim/src/vec3.hpp:29:28: warning: unused parameter ‘a’ [-Wunused-parameter]
   29 | inline Vec3 operator-(Vec3 a, const Vec3& b) {
      |                       ~~~~~^
/home/baker/intercept-sim/src/vec3.hpp:29:43: warning: unused parameter ‘b’ [-Wunused-parameter]
   29 | inline Vec3 operator-(Vec3 a, const Vec3& b) {
      |                               ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp: At global scope:
/home/baker/intercept-sim/src/vec3.hpp:33:13: error: redefinition of ‘Vec3 operator*(double, const Vec3&)’
   33 | inline Vec3 operator*(double s, const Vec3& v) {
      |             ^~~~~~~~
/home/baker/intercept-sim/src/vec3.hpp:25:13: note: ‘Vec3 operator*(double, const Vec3&)’ previously defined here
   25 | inline Vec3 operator*(double s, const Vec3& v) {
      |             ^~~~~~~~
/home/baker/intercept-sim/src/vec3.hpp: In function ‘Vec3 operator*(const Vec3&, double)’:
/home/baker/intercept-sim/src/vec3.hpp:39:5: error: return-statement with no value, in function returning ‘Vec3’ [-fpermissive]
   39 |     return /* call the operator above by just writing s * v */;
      |     ^~~~~~
/home/baker/intercept-sim/src/vec3.hpp:38:35: warning: unused parameter ‘v’ [-Wunused-parameter]
   38 | inline Vec3 operator*(const Vec3& v, double s) {
      |                       ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp:38:45: warning: unused parameter ‘s’ [-Wunused-parameter]
   38 | inline Vec3 operator*(const Vec3& v, double s) {
      |                                      ~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp: In function ‘Vec3 operator/(const Vec3&, double)’:
/home/baker/intercept-sim/src/vec3.hpp:44:5: error: return-statement with no value, in function returning ‘Vec3’ [-fpermissive]
   44 |     return /* reuse * again */;
      |     ^~~~~~
/home/baker/intercept-sim/src/vec3.hpp:43:35: warning: unused parameter ‘v’ [-Wunused-parameter]
   43 | inline Vec3 operator/(const Vec3& v, double s) {
      |                       ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp:43:45: warning: unused parameter ‘s’ [-Wunused-parameter]
   43 | inline Vec3 operator/(const Vec3& v, double s) {
      |                                      ~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp: In function ‘double dot(const Vec3&, const Vec3&)’:
/home/baker/intercept-sim/src/vec3.hpp:49:5: error: return-statement with no value, in function returning ‘double’ [-fpermissive]
   49 |     return /* the formula you know */;
      |     ^~~~~~
/home/baker/intercept-sim/src/vec3.hpp:48:31: warning: unused parameter ‘a’ [-Wunused-parameter]
   48 | inline double dot(const Vec3& a, const Vec3& b) {
      |                   ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp:48:46: warning: unused parameter ‘b’ [-Wunused-parameter]
   48 | inline double dot(const Vec3& a, const Vec3& b) {
      |                                  ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp: In function ‘Vec3 cross(const Vec3&, const Vec3&)’:
/home/baker/intercept-sim/src/vec3.hpp:54:31: error: expected primary-expression before ‘,’ token
   54 |     return { /* x component */,
      |                               ^
/home/baker/intercept-sim/src/vec3.hpp:55:31: error: expected primary-expression before ‘,’ token
   55 |              /* y component */,
      |                               ^
/home/baker/intercept-sim/src/vec3.hpp:56:32: error: could not convert ‘{<expression error>, <expression error>}’ from
<brace-enclosed initializer list>’ to ‘Vec3’
   56 |              /* z component */ };
      |                                ^
      |                                |
      |                                <brace-enclosed initializer list>
/home/baker/intercept-sim/src/vec3.hpp:53:31: warning: unused parameter ‘a’ [-Wunused-parameter]
   53 | inline Vec3 cross(const Vec3& a, const Vec3& b) {
      |                   ~~~~~~~~~~~~^
/home/baker/intercept-sim/src/vec3.hpp:53:46: warning: unused parameter ‘b’ [-Wunused-parameter]
   53 | inline Vec3 cross(const Vec3& a, const Vec3& b) {
      |                                  ~~~~~~~~~~~~^
gmake[2]: *** [CMakeFiles/sim.dir/build.make:76: CMakeFiles/sim.dir/src/main.cpp.o] Error 1
gmake[1]: *** [CMakeFiles/Makefile2:83: CMakeFiles/sim.dir/all] Error 2
gmake: *** [Makefile:91: all] Error 2
baker@Bakr-PC:~/intercept-sim$
Good — this is your first real C++ error wall, and it's a perfect teachable one. Two things happened:

1. The /* ... */ blanks are comments — the compiler ignores them. My skeleton was a fill-in-the-blank template: everywhere you see /* ... */, you were meant to delete the comment and type real code. Pasted as-is, the functions have no return value, hence all the return-statement with no value errors and unused parameter warnings (the compiler noticing you never touched a or b — a smell that a function body is missing).

2. You now have operator*(double, const Vec3&) twice. The skeleton I showed included your existing functions for placement context, and it got pasted into the file that already had them. That's the redefinition ... previously defined here error — same function defined at line 25 and again at line 33. Delete one of the two copies (keep the one with the body, or either if both have bodies).

Note how the very first error message pointed at the real problem — that's why I said read errors top-down.

Here's what "filled in" looks like, using two of them — pattern for the rest:


// inside the struct:
Vec3& operator-=(const Vec3& o) {
    x -= o.x; y -= o.y; z -= o.z;
    return *this;
}

// below the struct:
inline Vec3 operator-(Vec3 a, const Vec3& b) {
    a -= b;
    return a;
}

inline Vec3 operator*(const Vec3& v, double s) {
    return s * v;              // calls the (double, Vec3) overload — no new math
}
Now yours, replacing each comment with code:

operator/ body: return (1.0 / s) * v;— again reusing *.
dot body: return $a_x b_x + a_y b_y + a_z b_z$ — written as a.x * b.x + ....
cross body: the three components of $\vec a \times \vec b$ inside the braces: $(a_y b_z - a_z b_y,; a_z b_x - a_x b_z,; a_x b_y - a_y b_x)$ — translate each into a.y * b.z - a.z * b.y style, one per slot.
Edit src/vec3.hpp, make sure every /* */ placeholder is gone and operator*(double, const Vec3&) appears exactly once, then:


cmake --build build && ./build/sim
Expected: dot = 32, cross = -3 6 -3, norm = 3.74166, and zero warnings. Paste what you get.

I don t understand what I should do
No problem — my fault for giving you a half-template. Let's make it dead simple: replace the entire contents of src/vec3.hpp with the complete file below. Delete everything that's in the file now, so nothing appears twice.


nano src/vec3.hpp
(In nano: Ctrl+K repeatedly deletes lines; or just select-all and delete. Then paste this.)


#pragma once

#include <cmath>

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;

    Vec3& operator+=(const Vec3& o) {
        x += o.x; y += o.y; z += o.z;
        return *this;
    }

    Vec3& operator-=(const Vec3& o) {
        x -= o.x; y -= o.y; z -= o.z;
        return *this;
    }

    double norm() const {
        return std::sqrt(x * x + y * y + z * z);
    }
};

inline Vec3 operator+(Vec3 a, const Vec3& b) {
    a += b;
    return a;
}

inline Vec3 operator-(Vec3 a, const Vec3& b) {
    a -= b;
    return a;
}

inline Vec3 operator*(double s, const Vec3& v) {
    return {s * v.x, s * v.y, s * v.z};
}

inline Vec3 operator*(const Vec3& v, double s) {
    return s * v;
}

inline Vec3 operator/(const Vec3& v, double s) {
    return (1.0 / s) * v;
}

inline double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}
Save (Ctrl+O, Enter, Ctrl+X), then build and run:


cmake --build build && ./build/sim
You should see dot = 32, cross = -3 6 -3, norm = 3.74166 and no warnings.

Then, before moving on, read the file once top to bottom — it's short, and it contains every C++ idea from this step. Check yourself with three questions:

Why does operator- work without writing any subtraction math in it? (Where does the actual - happen?)
There are two functions called operator*. How does the compiler know which one to use when you write 2.0 * v versus v * 2.0?
Why is there a const at the end of double norm() const?
Give me your answers in a sentence each — rough wording is fine, I just want to confirm the ideas landed before we build the RK4 integrator on top of this file. If any of the three feels fuzzy, say which one and I'll explain it differently.

\\wsl.localhost\Ubuntu\home\baker\intercept-sim\src\vec3.hpp
can explian in an easy way how all these are linked together the cmake the c++ and all files in the project to understand because I m begenner in this
Great question to ask early — this confusion trips up almost everyone, and once it clicks the whole project stops feeling like magic. Let me walk through your actual files.

The one-sentence version
You write source files → CMake sets up the build → the compiler turns your .cpp into a program → you run that program. Everything else is detail on those four steps.

What each file in your project is
Here's your ~/intercept-sim/ folder and what each piece does:

File/folder	Who writes it	What it's for
src/main.cpp	You	Actual C++ code. The program starts here (int main()).
src/vec3.hpp	You	More C++ code — your Vec3 math. A "header," meaning shared code.
CMakeLists.txt	You	The recipe: "build a program called sim out of these source files."
build/	CMake (auto)	Scratch folder. Holds the Makefiles CMake generates + the final sim program. You never edit this; you can delete it and regenerate anytime.
ROADMAP.md, steps.md	notes	Just text for humans. The compiler ignores them entirely.
How C++ files talk to each other: .cpp vs .hpp
This is the part beginners find weird, so let's be concrete.

Your main.cpp has this line at the top:


#include "vec3.hpp"
#include means literally "copy-paste the entire contents of vec3.hpp right here." That's all it does — a copy-paste, done automatically before compiling. So after that line, main.cpp "knows about" Vec3, dot, cross, etc., because their code is now sitting right there in the file.

Why split into two files at all, instead of dumping everything in main.cpp?

.hpp (header) = reusable definitions you want many files to share. Later, your integrator.cpp, guidance.cpp, and seeker.cpp will all #include "vec3.hpp" — they all need vectors. Write it once, include it everywhere.
.cpp (source) = the actual work of one part of the program.
Think of a header as a toolbox you carry into any room that needs it. #include is you bringing the toolbox in.

(Side note — remember #pragma once at the top of vec3.hpp? Now it makes sense: if two headers both include vec3.hpp, the copy-paste would happen twice and you'd get "Vec3 defined twice" errors. #pragma once says "only paste me in once per file.")

What CMake actually does, and why you need it
The compiler (g++) is the thing that turns C++ text into a runnable program. For one file you could call it by hand:


g++ -std=c++17 -Wall src/main.cpp -o sim
That works today. But by Phase 2 you'll have 8 source files, warning flags, optimization settings, and later external libraries. Typing that command correctly every time, in the right order, is error-prone misery.

CMake is a tool that writes that compiler command for you. Your CMakeLists.txt is a short description of what you want:


add_executable(sim src/main.cpp)          # "make a program 'sim' from these files"
target_compile_options(sim PRIVATE -Wall -Wextra -O2)   # "with these flags"
CMake reads that and generates all the low-level build machinery in build/. You describe the goal; CMake figures out the exact g++ incantations. That's the whole point of it — it's a build system generator, a recipe-reader that produces the tedious commands.

The two commands, and why there are two

cmake -B build        # ① CONFIGURE
cmake --build build   # ② BUILD
① Configure — CMake reads CMakeLists.txt and sets up the build/ folder with instructions. You only re-run this when you change CMakeLists.txt (e.g. add a new source file). It's the "read the recipe" step.

② Build — the compiler actually runs, reads your .cpp/.hpp files, and produces build/sim. You run this every time you edit code. It's the "cook the meal" step.

That's why editing main.cpp only needs step ②, but adding a new file to CMakeLists.txt needs ① then ②.

The full journey of one run
Here's what happens end-to-end when you edit code and rebuild:


   YOU EDIT              CMAKE + COMPILER DO              YOU GET
┌──────────────┐
│ main.cpp     │──┐
│  #include    │  │   cmake --build build:
│  "vec3.hpp"  │  │   1. paste vec3.hpp into main.cpp
├──────────────┤  ├──▶ 2. g++ compiles the combined   ──▶  build/sim
│ vec3.hpp     │──┘      text into machine code             (runnable
│  Vec3, dot…  │      3. link it into a program             program)
└──────────────┘

            then:  ./build/sim   ──▶   prints your output
So the chain is: your .cpp/.hpp files are the ingredients → CMakeLists.txt is the recipe → CMake reads the recipe and directs the compiler → the compiler produces build/sim → you run it and see output.

The mental model to keep
.hpp / .cpp = your code (the only files you'll spend real time in).
#include = copy-paste this header here (how files share code).
CMakeLists.txt = your instructions to CMake (what to build).
CMake = a robot that writes compiler commands so you don't have to.
build/ = the robot's workspace + the finished program (disposable).
cmake -B build = read the recipe (rarely). cmake --build build = cook (every edit).
Does this framing make it click? If any single arrow in that flow is still fuzzy — say, "why can't I just run main.cpp directly like a Python script?" (a genuinely good question with a real answer) — point at it and I'll zoom in. Otherwise, once this feels solid, the next step is writing the RK4 integrator on top of your Vec3, and you'll see #include "vec3.hpp" do its job for real.

The physics, in one breath
A projectile's state is its position and velocity. The rules of motion say:

rate of change of position = velocity
rate of change of velocity = gravity (pointing down)
That's a pair of coupled ODEs. RK4 is just a very accurate way to step them forward in time.

Step 1 — add a State to your toolbox
Notice this reuses your Vec3 operators. Put this in a new file src/state.hpp:


#pragma once

#include "vec3.hpp"

struct State {
    Vec3 pos;
    Vec3 vel;
};

// State needs its own + and * so the RK4 formula below reads like math.
// These just delegate to the Vec3 operators you already wrote.
inline State operator+(const State& a, const State& b) {
    return {a.pos + b.pos, a.vel + b.vel};
}

inline State operator*(double s, const State& a) {
    return {s * a.pos, s * a.vel};
}
See what just happened — because Vec3 already knows how to add and scale itself, State gets those powers almost for free. That's the whole reason we built Vec3 first.

Step 2 — the integrator, src/main.cpp
Replace main.cpp entirely with this:


#include <iostream>
#include <fstream>
#include "vec3.hpp"
#include "state.hpp"

// The physics: given a state, what are its rates of change?
State derivative(const State& s) {
    Vec3 gravity{0.0, 0.0, -9.81};   // m/s^2, pointing down (−z)
    return { s.vel,      // d(pos)/dt = velocity
             gravity };  // d(vel)/dt = gravity
}

// One RK4 step: sample the slope 4 times across dt and average them.
State rk4_step(const State& s, double dt) {
    State k1 = derivative(s);
    State k2 = derivative(s + (dt / 2.0) * k1);
    State k3 = derivative(s + (dt / 2.0) * k2);
    State k4 = derivative(s + dt * k3);
    return s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

int main() {
    // Launch: 100 m/s at 45°, in the x–z plane.
    double speed = 100.0;
    double angle = 45.0 * M_PI / 180.0;   // degrees -> radians
    State s;
    s.pos = {0.0, 0.0, 0.0};
    s.vel = {speed * std::cos(angle), 0.0, speed * std::sin(angle)};

    double dt = 0.01;   // time step, seconds
    double t  = 0.0;

    std::ofstream out("traj.csv");
    out << "t,x,y,z\n";                 // header row

    // Integrate until the projectile falls back to the ground (z < 0).
    while (s.pos.z >= 0.0) {
        out << t << "," << s.pos.x << "," << s.pos.y << "," << s.pos.z << "\n";
        s = rk4_step(s, dt);
        t += dt;
    }

    std::cout << "Done. Wrote traj.csv, flight time approx " << t << " s\n";
    return 0;
}
The key ideas:

derivative() is the physics; rk4_step() is the math. They're separate on purpose. Later, to simulate a missile instead of a rock, you'll swap out derivative() and leave RK4 untouched. That separation is the single most important design choice in the whole project.
Why RK4 and not just Euler? Simple Euler (s = s + dt * derivative(s)) uses the slope only at the start of the step, so it drifts. RK4 samples the slope four times — start (k1), twice in the middle (k2, k3), and end (k4) — then takes a weighted average. That averaging cancels error down to 4th order, meaning halving dt cuts error ~16×. It's the workhorse integrator in aerospace for exactly this reason.
std::ofstream out("traj.csv") opens a file for writing; out << ... writes to it just like std::cout writes to the screen. Same <<, different destination. The file auto-closes when out goes out of scope at the end of main (that's RAII — a C++ idea we'll name properly later).
#include "state.hpp" — your toolbox metaphor in action; and because both headers have #pragma once, the fact that state.hpp also includes vec3.hpp causes no double-definition trouble.
Step 3 — build and run
CMakeLists.txt doesn't change (still just src/main.cpp — the .hpp files ride along via #include), so only the build step:


cmake --build build && ./build/sim
You should see a flight time around 14.4 s, and a new traj.csv in the folder. Peek at it: head traj.csv.

Step 4 — plot it (your home turf)
Put this in scripts/plot.py:


import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("traj.csv")
plt.plot(df["x"], df["z"])
plt.xlabel("x (m)")
plt.ylabel("z (m)")
plt.title("Projectile trajectory (RK4)")
plt.grid(True)
plt.axis("equal")
plt.savefig("traj.png", dpi=120)
print("saved traj.png")
Run it from the project root (where traj.csv lives):


python3 scripts/plot.py
You'll get a clean parabola. Sanity check with physics you know: 100 m/s at 45° should give range = v²·sin(2θ)/g = 100²·sin(90°)/9.81 ≈ 1019 m, and flight time 2·v·sin(45°)/g ≈ 14.4 s. If your plot's x hits ~1019 and the run printed ~14.4 s, your integrator is correct. Always validate a simulator against a closed-form answer before trusting it — that habit is the whole ethos of this project.

Your turn — one modification
Once the parabola works, make it yours: change gravity so it points a bit sideways (e.g. Vec3 gravity{2.0, 0.0, -9.81} — like a steady wind), rebuild, replot, and predict before you look whether the range grows or shrinks. This proves to you that you understand where the physics lives and that editing it is a one-line change — which is exactly the muscle M1 needs when we turn this rock into a maneuvering target.

Run through steps 1–4, paste the printed flight time (and the plot if you want), and tell me your prediction for the sideways-gravity experiment. Then we close out M0 with a git commit and move to M1.

The idea in one line
A template is a recipe the compiler stamps out for each type you use it with. You write rk4_step with a placeholder type called State; when you call it with your real State, the compiler generates a version specialized for that type. Call it later with an EngagementState, and it silently stamps out a second version. One source, many concrete functions — zero copy-paste.

Step 1 — put the generic integrator in its own header
Make src/integrator.hpp:


#pragma once

// Generic RK4 stepper.
//   State     — any type with operator+ and scalar operator* (your State qualifies)
//   DerivFunc — anything callable as derivative(state) that returns a State
template <typename State, typename DerivFunc>
State rk4_step(const State& s, double dt, DerivFunc derivative) {
    State k1 = derivative(s);
    State k2 = derivative(s + (dt / 2.0) * k1);
    State k3 = derivative(s + (dt / 2.0) * k2);
    State k4 = derivative(s + dt * k3);
    return s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}
Two new things, both worth understanding:

template <typename State, typename DerivFunc> — this line declares two placeholder types. State is no longer your State struct; it's a stand-in that becomes whatever you pass in. DerivFunc is the type of the physics function — because in C++ even functions have types, and we want to pass the physics in as an argument rather than hard-code it.
DerivFunc derivative as a parameter — RK4 no longer knows or cares which physics it's stepping. You hand it the derivative function at the call site. That's the decoupling that lets one integrator serve the projectile, the target, and the interceptor.
Why does this live in a header (.hpp), not a .cpp? Real C++ rule you need to know: a template isn't compiled until someone uses it with a concrete type — the compiler needs to see the full template source at every call site to stamp out the specialized version. So template code goes in headers, where #include copy-pastes it wherever it's needed. This is the reason C++ libraries are so header-heavy.

Step 2 — update main.cpp to use it
Delete the rk4_step function from main.cpp (it now lives in the header), add the include, and pass derivative at the call site. The two changes:


#include "integrator.hpp"     // add near your other includes

        s = rk4_step(s, dt, derivative);    // was: rk4_step(s, dt)
Everything else in main.cpp stays. Notice you did not have to write rk4_step<State>(...) with the type spelled out — the compiler infers State and DerivFunc from the arguments you passed. That inference is why templates feel almost invisible when they work.

Step 3 — build and confirm nothing changed

cmake --build build && ./build/sim && python scripts/plot.py
This is a refactor — you restructured the code without changing behavior, so you should get the exact same trajectory as before. That's the point: same physics, better-organized code. If the range and flight time match your last run, the template works.

If the compiler throws a wall of errors mentioning your template: that's the classic template downside — errors are verbose because they're reported against the stamped-out version. Paste the first one and we'll decode it.

Why this matters (the payoff you'll feel next)
Once RK4 is generic, adding the interceptor is almost free: you'll define a new EngagementState (target position/velocity + interceptor position/velocity), write a new derivative for it, and call the same rk4_step — no integrator changes at all. That's the moment templates stop being a vocabulary word and start saving you real work.

Run the three steps, confirm the trajectory is unchanged, and commit it:


git add -A && git commit -m "M1: generic templated RK4 integrator"
Then tell me it's building clean, and we'll add the second target model — a weaving target (one that dodges sideways with sinusoidal acceleration), which is the thing that'll later make your guidance laws sweat.