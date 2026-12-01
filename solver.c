// Two-phase Rubik's Cube search core (Kociemba's algorithm) for main.ts. Built with Zig 0.13's C compiler
// (pip install ziglang==0.13.0), exporting init solve IN_STATE IN_MAP IN_SIB OUT_MOVES OUT_LEN OUT_VIEW OUT_NODES:
//   python3 -m ziglang cc -target wasm32-freestanding -Os -mbulk-memory -nostdlib -Wl,--no-entry \
//     -Wl,-z,stack-size=1048576 -Wl,--export=init -Wl,--export=solve ... -o solver.wasm solver.c
#define P1MAXD 7 // phase-1 table exact to depth P1MAXD + 1
// No libc: tables are built at start-up from the six face turns.
typedef unsigned char u8; typedef signed char i8; typedef unsigned short u16; typedef int i32;
typedef long long i64; typedef unsigned int u32;

void *memset(void *d, int c, unsigned long n) { return __builtin_memset(d, c, n); }
void *memcpy(void *d, const void *s, unsigned long n) { u8 *p = d; const u8 *q = s; while (n--) *p++ = *q++; return d; }

typedef struct { u8 cp[8], co[8], ep[12], eo[12]; } cc;
static const cc BASIC[6] = {
  {{3,0,1,2,4,5,6,7},{0,0,0,0,0,0,0,0},{3,0,1,2,4,5,6,7,8,9,10,11},{0,0,0,0,0,0,0,0,0,0,0,0}},
  {{4,1,2,0,7,5,6,3},{2,0,0,1,1,0,0,2},{8,1,2,3,11,5,6,7,4,9,10,0},{0,0,0,0,0,0,0,0,0,0,0,0}},
  {{1,5,2,3,0,4,6,7},{1,2,0,0,2,1,0,0},{0,9,2,3,4,8,6,7,1,5,10,11},{0,1,0,0,0,1,0,0,1,1,0,0}},
  {{0,1,2,3,5,6,7,4},{0,0,0,0,0,0,0,0},{0,1,2,3,5,6,7,4,8,9,10,11},{0,0,0,0,0,0,0,0,0,0,0,0}},
  {{0,2,6,3,4,1,5,7},{0,1,2,0,0,2,1,0},{0,1,10,3,4,5,9,7,8,2,6,11},{0,0,0,0,0,0,0,0,0,0,0,0}},
  {{0,1,3,7,4,5,2,6},{0,0,1,2,0,0,2,1},{0,1,2,11,4,5,6,10,8,9,3,7},{0,0,0,1,0,0,0,1,0,0,1,1}},
};
static cc MV[18], IDC;
static void mul(const cc *a, const cc *b, cc *r) {
  for (int i = 0; i < 8; i++) { r->cp[i] = a->cp[b->cp[i]]; r->co[i] = (a->co[b->cp[i]] + b->co[i]) % 3; }
  for (int i = 0; i < 12; i++) { r->ep[i] = a->ep[b->ep[i]]; r->eo[i] = (a->eo[b->ep[i]] + b->eo[i]) & 1; }
}
static int Cn[13][13];
static int permRank(const u8 *a, int n) { int r = 0; for (int i = 0; i < n; i++) { int c = 0; for (int j = i + 1; j < n; j++) if (a[j] < a[i]) c++; r = r * (n - i) + c; } return r; }
static int twistOf(const cc *s) { int t = 0; for (int i = 0; i < 7; i++) t = t * 3 + s->co[i]; return t; }
static int flipOf(const cc *s) { int t = 0; for (int i = 0; i < 11; i++) t = t * 2 + s->eo[i]; return t; }
static int ssOf(const cc *s) { int a = 0, x = 0; u8 e4[4];
  for (int j = 11; j >= 0; j--) if (s->ep[j] >= 8) { int k = x + 1, n = 11 - j; a += (k > n) ? 0 : Cn[n][k]; e4[3 - x] = s->ep[j] - 8; x++; }
  return a * 24 + permRank(e4, 4); }
static int cpOf(const cc *s) { return permRank(s->cp, 8); }
static int ep8Of(const cc *s) { return permRank(s->ep, 8); }

static const int P2M[10] = {0, 1, 2, 4, 7, 9, 10, 11, 13, 16};
static int ALLM[18];
static cc QBUF[40320]; static u8 SEEN[40320];
static void moveTable(int N, int (*enc)(const cc *), const int *moves, int nm, u16 *T) {
  memset(SEEN, 0, sizeof SEEN); int qn = 1, qi = 0; QBUF[0] = IDC; SEEN[enc(&IDC)] = 1;
  while (qi < qn) { cc s = QBUF[qi++]; int c = enc(&s);
    for (int k = 0; k < nm; k++) { cc t; mul(&s, &MV[moves[k]], &t); int d = enc(&t); if (!SEEN[d]) { SEEN[d] = 1; QBUF[qn++] = t; } T[c * nm + k] = (u16)d; } }
  (void)N;
}
static u16 TW[2187 * 18], FL[2048 * 18], SS[11880 * 18], CPM[40320 * 18], EP8[40320 * 10];
static u16 SL[495 * 18], SP2[24 * 10], CP2[40320 * 10];
static i8 PCS[40320 * 24], PES[40320 * 24];

static void prune(int N1, const u16 *M1, int N2, const u16 *M2, int nm, i8 *T) {
  int N = N1 * N2; memset(T, -1, N); T[0] = 0; int done = 1;
  for (int d = 0; done < N; d++)
    for (int i = 0; i < N; i++) { if (T[i] != d) continue; int a = i / N2, b = i - a * N2;
      for (int m = 0; m < nm; m++) { int j = M1[a * nm + m] * N2 + M2[b * nm + m]; if (T[j] < 0) { T[j] = d + 1; done++; } } }
}


// ---- corner pattern table, reduced by the 8 rotations that keep the U-D axis (they leave corner twist unmoved) ----
static u32 LA[1600000], LB[1600000];
static cc SYM[8]; static int SYMI[8];
static u16 CPCLS[40320]; static u8 CPSYM[40320]; static u16 CPREP[5600]; static u8 CPSTAB[5600];
static u16 TWC[2187 * 8];
static u8 *CPR; static int NCLS;
static u8 CPRBUF[5600 * 2187];
static void cmul(const cc *a, const cc *b, cc *r) { for (int i = 0; i < 8; i++) { r->cp[i] = a->cp[b->cp[i]]; r->co[i] = (a->co[b->cp[i]] + b->co[i]) % 3; } }
static void conj(const cc *c, int s, cc *r) { cc t; cmul(&SYM[SYMI[s]], c, &t); cmul(&t, &SYM[s], r); }
static void decodeTwist(int t, cc *c) { int sum = 0; for (int i = 6; i >= 0; i--) { c->co[i] = t % 3; sum += t % 3; t /= 3; } c->co[7] = (3 - sum % 3) % 3; }
static void decodeCp(int x, cc *c) { // inverse of permRank
  int dig[8]; for (int i = 7; i >= 0; i--) { int b = 8 - i; dig[i] = x % b; x /= b; }
  u8 used[8] = {0}; for (int i = 0; i < 8; i++) { int k = dig[i]; for (int v = 0; v < 8; v++) if (!used[v]) { if (k == 0) { c->cp[i] = v; used[v] = 1; break; } k--; } }
}
static void buildCorner(void) {
  static const u8 U4[8] = {3, 0, 1, 2, 7, 4, 5, 6}, F2[8] = {5, 4, 7, 6, 1, 0, 3, 2};
  cc u4 = IDC, f2 = IDC, c = IDC; for (int i = 0; i < 8; i++) { u4.cp[i] = U4[i]; f2.cp[i] = F2[i]; }
  int k = 0; for (int a = 0; a < 2; a++) { for (int b = 0; b < 4; b++) { SYM[k++] = c; cc t; cmul(&c, &u4, &t); c = t; } cc t; cmul(&c, &f2, &t); c = t; }
  for (int a = 0; a < 8; a++) for (int b = 0; b < 8; b++) { cc t; cmul(&SYM[a], &SYM[b], &t); if (cpOf(&t) == 0) SYMI[a] = b; }
  for (int t = 0; t < 2187; t++) { cc x = IDC; decodeTwist(t, &x); for (int s = 0; s < 8; s++) { cc y; conj(&x, s, &y); TWC[t * 8 + s] = twistOf(&y); } }
  for (int i = 0; i < 40320; i++) CPCLS[i] = 0xffff;
  NCLS = 0;
  for (int i = 0; i < 40320; i++) {
    if (CPCLS[i] != 0xffff) continue;
    cc x = IDC; decodeCp(i, &x); CPREP[NCLS] = i; CPSTAB[NCLS] = 0;
    for (int s = 0; s < 8; s++) { cc y; conj(&x, s, &y); int j = cpOf(&y); if (j == i) CPSTAB[NCLS] |= 1 << s;
      if (CPCLS[j] == 0xffff) { CPCLS[j] = NCLS; } }
    NCLS++;
  }
  // CPSYM[j]: a sym s with conj(j, s) == rep
  for (int j = 0; j < 40320; j++) { cc x = IDC; decodeCp(j, &x); int r = CPREP[CPCLS[j]];
    for (int s = 0; s < 8; s++) { cc y; conj(&x, s, &y); if (cpOf(&y) == r) { CPSYM[j] = s; break; } } }
  CPR = CPRBUF; int N = NCLS * 2187; memset(CPR, 0xff, N);
  CPR[0] = 0; LA[0] = 0; int na = 1; u32 *cur = LA, *nxt = LB;
  for (int d = 0; d < 8; d++) { // forward from lists while the layers are small
    int nn = 0;
    for (int q = 0; q < na; q++) { u32 i = cur[q];
      int cl = i / 2187, t = i - cl * 2187, r = CPREP[cl];
      for (int m = 0; m < 18; m++) { int c2 = CPM[r * 18 + m], t2 = TW[t * 18 + m]; int k2 = CPCLS[c2]; int tt = TWC[t2 * 8 + CPSYM[c2]];
        u32 j = (u32)k2 * 2187 + tt; if (CPR[j] == 0xff) { CPR[j] = d + 1; if (d < 7) nxt[nn++] = j; }
        int st = CPSTAB[k2]; if (st != 1) for (int s = 1; s < 8; s++) if (st >> s & 1) { u32 j2 = (u32)k2 * 2187 + TWC[tt * 8 + s]; if (CPR[j2] == 0xff) { CPR[j2] = d + 1; if (d < 7) nxt[nn++] = j2; } } } }
    u32 *sw = cur; cur = nxt; nxt = sw; na = nn;
  }
  for (int d = 8; d < 12; d++) { // backward: an unreached state one move from depth d is at depth d + 1
    for (int i = 0; i < N; i++) { if (CPR[i] != 0xff) continue;
      int cl = i / 2187, t = i - cl * 2187, r = CPREP[cl];
      for (int m = 0; m < 18; m++) { int c2 = CPM[r * 18 + m], t2 = TW[t * 18 + m];
        if (CPR[CPCLS[c2] * 2187 + TWC[t2 * 8 + CPSYM[c2]]] == d) { CPR[i] = d + 1; break; } } }
  }
}
static inline int cdist(int cp, int t) { return CPR[CPCLS[cp] * 2187 + TWC[t * 8 + CPSYM[cp]]]; }

// ---- phase-1 table over (flip, slice) symmetry classes x twist, under the 16 symmetries that keep the U-D axis ----
// Exact to depth 8 by breadth-first search; every state not reached is at least 9 moves from phase 2 and stored as 9.
#define NFS 64430
static cc S16[16]; static int S16I[16];
static u16 FSCLS[2048 * 495]; static u8 FSSYM[2048 * 495]; static i32 FSREP[NFS]; static u16 FSSTAB[NFS];
static u16 TWC16[2187 * 16];
static u8 P1[NFS * 2187 / 2 + 1]; // 4 bits per entry
#define G1(i) (P1[(i) >> 1] >> (((i) & 1) << 2) & 15)
#define S1(i, v) (P1[(i) >> 1] = (u8)((P1[(i) >> 1] & (0xf0 >> (((i) & 1) << 2))) | ((v) << (((i) & 1) << 2))))
static void mmul(const cc *a, const cc *b, cc *r) { // corners may be mirrored (orientation 3..5)
  for (int i = 0; i < 8; i++) { int oa = a->co[b->cp[i]], ob = b->co[i], o;
    r->cp[i] = a->cp[b->cp[i]];
    if (oa < 3 && ob < 3) { o = oa + ob; if (o >= 3) o -= 3; }
    else if (oa < 3) { o = oa + ob; if (o >= 6) o -= 3; }
    else if (ob < 3) { o = oa - ob; if (o < 3) o += 3; }
    else { o = oa - ob; if (o < 0) o += 3; }
    r->co[i] = o; }
  for (int i = 0; i < 12; i++) { r->ep[i] = a->ep[b->ep[i]]; r->eo[i] = (a->eo[b->ep[i]] + b->eo[i]) & 1; }
}
static void conj16(const cc *c, int s, cc *r) { cc t; mmul(&S16[S16I[s]], c, &t); mmul(&t, &S16[s], r); }
static u8 SLREP[495][12];
static void buildP1(void) {
  static const cc SU4 = {{3,0,1,2,7,4,5,6},{0,0,0,0,0,0,0,0},{3,0,1,2,7,4,5,6,11,8,9,10},{0,0,0,0,0,0,0,0,1,1,1,1}};
  static const cc SF2 = {{5,4,7,6,1,0,3,2},{0,0,0,0,0,0,0,0},{6,5,4,7,2,1,0,3,9,8,11,10},{0,0,0,0,0,0,0,0,0,0,0,0}};
  static const cc SLR = {{1,0,3,2,5,4,7,6},{3,3,3,3,3,3,3,3},{2,1,0,3,6,5,4,7,9,8,11,10},{0,0,0,0,0,0,0,0,0,0,0,0}};
  cc c = IDC, t; int k = 0;
  for (int a = 0; a < 2; a++) { for (int b = 0; b < 4; b++) { for (int l = 0; l < 2; l++) { S16[k++] = c; mmul(&c, &SLR, &t); c = t; } mmul(&c, &SU4, &t); c = t; } mmul(&c, &SF2, &t); c = t; }
  for (int a = 0; a < 16; a++) for (int b = 0; b < 16; b++) { mmul(&S16[a], &S16[b], &t); int ok = 1;
    for (int i = 0; i < 8; i++) if (t.cp[i] != i || t.co[i] != 0) ok = 0; for (int i = 0; i < 12; i++) if (t.ep[i] != i || t.eo[i] != 0) ok = 0; if (ok) S16I[a] = b; }
  for (int tw = 0; tw < 2187; tw++) { cc x = IDC; decodeTwist(tw, &x); for (int s = 0; s < 16; s++) { cc y; conj16(&x, s, &y); TWC16[tw * 16 + s] = twistOf(&y); } }
  for (int m = 0; m < 4096; m++) { int n = 0; for (int i = 0; i < 12; i++) n += m >> i & 1; if (n != 4) continue;
    cc x = IDC; int a = 8, b = 0; for (int i = 0; i < 12; i++) x.ep[i] = (m >> i & 1) ? a++ : b++;
    int sl = ssOf(&x) / 24; for (int i = 0; i < 12; i++) SLREP[sl][i] = x.ep[i]; }
  for (int i = 0; i < 2048 * 495; i++) FSCLS[i] = 0xffff;
  int nc = 0;
  for (int fs = 0; fs < 2048 * 495; fs++) {
    if (FSCLS[fs] != 0xffff) continue;
    cc x = IDC; int sl = fs / 2048, fl = fs % 2048; for (int i = 0; i < 12; i++) x.ep[i] = SLREP[sl][i];
    int sum = 0; for (int i = 10; i >= 0; i--) { x.eo[i] = fl & 1; sum += fl & 1; fl >>= 1; } x.eo[11] = sum & 1;
    FSREP[nc] = fs; FSSTAB[nc] = 0;
    for (int s = 0; s < 16; s++) { cc y; conj16(&x, s, &y); int f2 = (ssOf(&y) / 24) * 2048 + flipOf(&y);
      if (f2 == fs) FSSTAB[nc] |= 1 << s;
      if (FSCLS[f2] == 0xffff) { FSCLS[f2] = nc; FSSYM[f2] = S16I[s]; } }
    nc++;
  }
}
static void buildP1b(void) {
  memset(P1, (P1MAXD + 2) * 17, sizeof P1);
  S1(0, 0); LA[0] = 0; int na = 1;
  u32 *cur = LA, *nxt = LB;
  for (int d = 0; d <= P1MAXD; d++) {
    int nn = 0;
    int scan = d == P1MAXD; long n = scan ? (long)NFS * 2187 : na;
    for (long q = 0; q < n; q++) {
      u32 i; if (scan) { if (G1((u32)q) != P1MAXD) continue; i = (u32)q; } else i = cur[q];
      int cl = i / 2187, tw = i - cl * 2187, fs = FSREP[cl], sl = fs >> 11, fl = fs & 2047;
      for (int m = 0; m < 18; m++) {
        int f2 = SL[sl * 18 + m] * 2048 + FL[fl * 18 + m], tw2 = TW[tw * 18 + m];
        int k2 = FSCLS[f2], tt = TWC16[tw2 * 16 + FSSYM[f2]];
        u32 j = (u32)k2 * 2187 + tt;
        if (G1(j) == P1MAXD + 2) { S1(j, d + 1); if (d < P1MAXD - 1) nxt[nn++] = j; }
        int st = FSSTAB[k2];
        if (st != 1) for (int s = 1; s < 16; s++) if (st >> s & 1) { u32 j2 = (u32)k2 * 2187 + TWC16[tt * 16 + s]; if (G1(j2) == P1MAXD + 2) { S1(j2, d + 1); if (d < P1MAXD - 1) nxt[nn++] = j2; } }
      }
    }
    u32 *sw = cur; cur = nxt; nxt = sw; na = nn;
  }
}
static inline int p1of(int t, int f, int ss) { int fs = (ss / 24) * 2048 + f; u32 i = (u32)FSCLS[fs] * 2187 + TWC16[t * 16 + FSSYM[fs]]; return G1(i); }


void init(void) {
  for (int n = 0; n < 13; n++) for (int k = 0; k < 13; k++) Cn[n][k] = k == 0 ? 1 : n == 0 ? 0 : Cn[n - 1][k - 1] + Cn[n - 1][k];
  for (int i = 0; i < 8; i++) { IDC.cp[i] = i; IDC.co[i] = 0; } for (int i = 0; i < 12; i++) { IDC.ep[i] = i; IDC.eo[i] = 0; }
  for (int f = 0; f < 6; f++) { cc s = IDC; for (int p = 0; p < 3; p++) { cc t; mul(&s, &BASIC[f], &t); s = t; MV[f * 3 + p] = s; } }
  for (int i = 0; i < 18; i++) ALLM[i] = i;
  moveTable(2187, twistOf, ALLM, 18, TW); moveTable(2048, flipOf, ALLM, 18, FL); moveTable(11880, ssOf, ALLM, 18, SS);
  moveTable(40320, cpOf, ALLM, 18, CPM); moveTable(40320, ep8Of, P2M, 10, EP8);
  for (int s = 0; s < 495; s++) for (int m = 0; m < 18; m++) SL[s * 18 + m] = SS[s * 24 * 18 + m] / 24;
  for (int s = 0; s < 24; s++) for (int k = 0; k < 10; k++) SP2[s * 10 + k] = SS[s * 18 + P2M[k]];
  for (int c = 0; c < 40320; c++) for (int k = 0; k < 10; k++) CP2[c * 10 + k] = CPM[c * 18 + P2M[k]];
  prune(40320, CP2, 24, SP2, 10, PCS); prune(40320, EP8, 24, SP2, 10, PES);
  buildCorner(); buildP1(); buildP1b();

}

// ---- search ----
// Input: 6 views, each 40 bytes cubie state (cp co ep eo), plus for each view two 18-byte move maps to its sibling axes
// (indices of the sibling views given in SIB).
u8 IN_STATE[6 * 40]; u8 IN_MAP[6 * 2 * 18]; u8 IN_SIB[6 * 2];
u8 OUT_MOVES[40]; i32 OUT_LEN, OUT_VIEW; double OUT_NODES; i32 OUT_PROVEN; i32 OUT_D1;
static i64 nodes, limit; static int stopFirst; static int aborted, bestLen, D1, curView, maxP2cap;
static u8 path[40];
static int sT[40], sF[40], sS[40], sC[40], bT[40], bF[40], bS[40], cT[40], cF[40], cS[40];
static const u8 *mB, *mC; static u8 vep[12];



static int phase2(int cp, int ep, int sp, int rem, int lf, int g) {
  if (rem == 0) return cp == 0 && ep == 0 && sp == 0;
  nodes++;
  for (int k = 0; k < 10; k++) {
    int m = P2M[k], f = m / 3;
    if (f == lf || f == lf - 3) continue;
    int nc = CP2[cp * 10 + k], ns = SP2[sp * 10 + k], ne = EP8[ep * 10 + k];
    int h = PCS[nc * 24 + ns]; int h2 = PES[ne * 24 + ns]; if (h2 > h) h = h2;
    if (h >= rem) continue;
    path[g] = m;
    if (phase2(nc, ne, ns, rem - 1, f, g + 1)) return 1;
  }
  return 0;
}

static void leaf(int cp, int ss, int lf) {
  int maxP2 = bestLen - 1 - D1; if (maxP2 > maxP2cap) maxP2 = maxP2cap;
  if (maxP2 < 0) return;
  int h1 = PCS[cp * 24 + ss]; if (h1 > maxP2) return;
  u8 e[12], t[12]; for (int j = 0; j < 12; j++) e[j] = vep[j];
  for (int i = 0; i < D1; i++) { const u8 *p = MV[path[i]].ep; for (int j = 0; j < 12; j++) t[j] = e[p[j]]; for (int j = 0; j < 12; j++) e[j] = t[j]; }
  int ep = permRank(e, 8);
  int h = PES[ep * 24 + ss]; if (h1 > h) h = h1;
  for (int l2 = h; l2 <= maxP2; l2++)
    if (phase2(cp, ep, ss, l2, lf, D1)) {
      bestLen = D1 + l2; OUT_LEN = bestLen; OUT_VIEW = curView; for (int i = 0; i < bestLen; i++) OUT_MOVES[i] = path[i];
      if (stopFirst) aborted = 2;
      return;
    }
}

static void phase1(int g, int rem, int lf) {
  if (rem == 0) { leaf(sC[g], sS[g], lf); return; }
  if (++nodes > limit) { aborted = 1; return; }
  int t = sT[g], f = sF[g], ss = sS[g], cp = sC[g], tb = bT[g], fb = bF[g], sb = bS[g], tc = cT[g], fc2 = cF[g], sc = cS[g];
  int pmax = bestLen - 1 - D1; if (pmax > maxP2cap) pmax = maxP2cap;
  int tot = rem - 1 + pmax; // moves a child may still need: rest of phase 1 plus phase 2
  int hv[18];
  if (rem <= P1MAXD + 2) // batch the phase-1 table reads so the memory system can overlap them
    for (int m = 0; m < 18; m++) { int fc = m / 3; if (fc == lf || fc == lf - 3) continue; if (rem == 1 && (fc == 0 || fc == 3 || m % 3 == 1)) continue;
      int nt = TW[t * 18 + m], nf = FL[f * 18 + m], ns = SS[ss * 18 + m]; hv[m] = p1of(nt, nf, ns); }
  for (int m = 0; m < 18; m++) {
    int fc = m / 3;
    if (fc == lf || fc == lf - 3) continue;
    if (rem == 1 && (fc == 0 || fc == 3 || m % 3 == 1)) continue;
    if (rem <= P1MAXD + 2 && hv[m] >= rem) continue;
    int nt = TW[t * 18 + m], nf = FL[f * 18 + m], ns = SS[ss * 18 + m];
    int ncp = CPM[cp * 18 + m];
    if (tot <= 10 && cdist(ncp, nt) > tot) continue;
    int mb = mB[m], nbt = TW[tb * 18 + mb], nbf = FL[fb * 18 + mb], nbs = SS[sb * 18 + mb];
    if (tot <= P1MAXD + 1 && p1of(nbt, nbf, nbs) > tot) continue;
    int mc = mC[m], nct = TW[tc * 18 + mc], ncf = FL[fc2 * 18 + mc], ncs = SS[sc * 18 + mc];
    if (tot <= P1MAXD + 1 && p1of(nct, ncf, ncs) > tot) continue;
    int g1 = g + 1;
    sT[g1] = nt; sF[g1] = nf; sS[g1] = ns; sC[g1] = ncp;
    bT[g1] = nbt; bF[g1] = nbf; bS[g1] = nbs; cT[g1] = nct; cF[g1] = ncf; cS[g1] = ncs;
    path[g] = (u8)m;
    phase1(g1, rem - 1, fc);
    if (aborted) return;
  }
}

static cc viewc(int v) { cc s; const u8 *p = IN_STATE + v * 40; for (int i = 0; i < 8; i++) { s.cp[i] = p[i]; s.co[i] = p[8 + i]; } for (int i = 0; i < 12; i++) { s.ep[i] = p[16 + i]; s.eo[i] = p[28 + i]; } return s; }


// budget in nodes; startLen: only solutions shorter than this are wanted (99 = any)
void solve(double budget, int startLen, int cap, int first, int mask) {
  stopFirst = first; nodes = 0; limit = (i64)budget; aborted = 0; bestLen = startLen; OUT_LEN = -1; maxP2cap = cap;
  int vt[6], vf[6], vs[6], vc[6];
  for (int v = 0; v < 6; v++) { cc s = viewc(v); vt[v] = twistOf(&s); vf[v] = flipOf(&s); vs[v] = ssOf(&s); vc[v] = cpOf(&s); }
  for (D1 = 0; D1 < bestLen && !aborted; D1++) {
    for (int v = 0; v < 6 && !aborted; v++) {
      if (!(mask >> v & 1) || p1of(vt[v], vf[v], vs[v]) > D1) continue;
      cc s = viewc(v); for (int j = 0; j < 12; j++) vep[j] = s.ep[j];
      curView = v; mB = IN_MAP + v * 36; mC = IN_MAP + v * 36 + 18;
      int b = IN_SIB[v * 2], c = IN_SIB[v * 2 + 1];
      sT[0] = vt[v]; sF[0] = vf[v]; sS[0] = vs[v]; sC[0] = vc[v];
      bT[0] = vt[b]; bF[0] = vf[b]; bS[0] = vs[b]; cT[0] = vt[c]; cF[0] = vf[c]; cS[0] = vs[c];
      phase1(0, D1, -1);
    }
  }
  OUT_NODES = (double)nodes; OUT_PROVEN = aborted != 1; OUT_D1 = D1;
}
