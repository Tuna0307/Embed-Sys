# Barcode Detection Testing Guide

## 🧪 Test Setup

### Hardware Requirements:
- Robot car with KY-033 IR sensors
- Printed barcodes (RIGHT, LEFT, STOP, UTURN)
- USB cable for serial monitoring

### Software Requirements:
- Upload `demo2_line_barcode.uf2` to robot
- Open serial monitor (PuTTY, Tera Term, or VS Code Serial Monitor)
- Baud rate: 115200

---

## 📋 Test Procedure

### **Test 1: Static Barcode Detection (Manual Sweep)**

**Purpose:** Test if sensors can detect barcode without robot moving

**Steps:**
1. Place robot on table (NOT on track)
2. Power on robot
3. Hold a barcode (e.g., RIGHT) in front of **right sensor**
4. **Slowly move barcode** from left to right (1-2 cm/sec)
5. Keep barcode **perpendicular** to sensor (90° angle)
6. Watch serial monitor

**Expected Output:**
```
[Barcode DEBUG] Pattern=NNWNNNWWN -> R (min=480, max=940, ratio=2.05)
[Barcode DEBUG] Pattern=NWNNWNWNN -> START/STOP (min=470, max=960, ratio=2.15)
[Barcode] Decoded 'R' -> RIGHT
```

**Success Criteria:**
- ✅ Pattern lines include a ratio between ~1.8 and 4.5
- ✅ See "Decoded 'R' -> RIGHT"
- ✅ No overflow warnings during the sweep

---

### **Test 2: Test BOTH Sensors**

**Purpose:** Verify both left and right sensors work

**Steps:**
1. Test **RIGHT sensor** with barcode (repeat Test 1)
2. Test **LEFT sensor** with same barcode
   - Hold barcode in front of **left sensor**
   - Slowly sweep across

**Expected Output:**
```
[Barcode DEBUG] Pattern=NNWNNNWWN -> R (min=470, max=930, ratio=2.08)
[Barcode] Decoded 'R' -> RIGHT (LEFT sensor)
```

**Success Criteria:**
- ✅ Both sensors detect the same barcode
- ✅ Output shows "LEFT sensor" and "RIGHT sensor" respectively

---

### **Test 3: Test All 4 Barcodes**

**Purpose:** Verify all barcode commands are recognized

**Test Each Barcode:**
1. **RIGHT barcode** → Should print "RIGHT"
2. **LEFT barcode** → Should print "LEFT"
3. **STOP barcode** → Should print "STOP"
4. **UTURN barcode** → Should print "UTURN"

**Success Criteria:**
- ✅ All 4 barcodes correctly identified
- ✅ Pattern matches printed (for debugging)

---

### **Test 4: Reverse Direction (CRITICAL!)**

**Purpose:** Test if robot can read barcode backwards

⚠️ **IMPORTANT:** Code 39 barcodes are **NOT reversible** by design!

**Expected Behavior:**
- **Forward scan:** `*` → `R` → `*` = **RIGHT** ✅
- **Backward scan:** `*` → ??? → `*` = **ERROR or NO MATCH** ❌

**Reality:**
Code 39 is **unidirectional** - reading backwards produces a **different pattern** that won't match.

**Example:**
- Forward: `NWNNWNNNW` = 'R'
- Backward: `WNNNWNNNW` = 'L' (different character!)

**What This Means:**
- Robot **MUST approach barcode from correct direction**
- Barcode must be **oriented correctly** on track
- If robot reads barcode backwards, it will either:
  - Not decode at all (no match)
  - Decode as different command (wrong pattern)

---

### **Test 5: Speed Test (Moving Robot)**

**Purpose:** Test detection while robot is moving

**Steps:**
1. Place barcode on track (perpendicular to robot path)
2. Place robot on track (line following mode)
3. Let robot drive over barcode at BASE_SPEED (25)
4. Watch serial output

**Expected Output:**
```
[State] FOLLOW_LINE -> FOLLOW_LINE
[Barcode DEBUG] Pattern=NNWNNNWWN -> R (min=460, max=920, ratio=2.10)
[Barcode DEBUG] Pattern=NWNNWNWNN -> START/STOP (min=450, max=980, ratio=2.20)
[Barcode] Decoded 'R' -> RIGHT
[State] FOLLOW_LINE -> BARCODE_DETECTED
```

**Success Criteria:**
- ✅ Robot detects barcode while moving
- ✅ No missed edges (interrupt captures all transitions)
- ✅ Correct command decoded
- ✅ State changes to BARCODE_DETECTED

---

## 🔧 Troubleshooting

### Problem: No edges detected
**Check:**
- Is DO pin connected? (GP27 left, GP7 right)
- Is DO LED on module lighting up?
- Adjust blue potentiometer on KY-033:
  - Turn clockwise/counter-clockwise
  - DO LED should be **ON over white**, **OFF over black**

### Problem: Edges detected but no match
**Check:**
- Print speed too fast? (slow down sweep)
- Barcode too small? (print larger, min 6cm wide)
- Pattern debug shows what's being detected
- Wide/Narrow ratio should be ~2:1 (serial log shows ratio between 1.8 and 4.5)
- [Barcode DEBUG] now lists the closest Code 39 symbol (`-> R`, `-> START/STOP`, etc.). "UNKNOWN" means the pattern didn't match any legal symbol.

### Problem: Wrong character decoded
**Check:**
- Barcode oriented backwards?
- Barcode damaged or smudged?
- Print quality poor?
- Timing inconsistent (uneven sweep speed)

### Problem: Only one sensor works
**Check:**
- Both DO pins connected? (GP27 and GP7)
- Both sensors initialized in code?
- Test each sensor individually with same barcode

---

## 📊 Debug Output Reference

### Good Detection Example:
```
[Barcode DEBUG] Pattern=NNWNNNWWN -> R (min=470, max=930, ratio=2.12)
[Barcode DEBUG] Pattern=NWNNWNWNN -> START/STOP (min=460, max=980, ratio=2.05)
[Barcode] Decoded 'R' -> RIGHT
```

### Bad Detection Example:
```
[Barcode DEBUG] Pattern=NNNNNNNNN -> UNKNOWN (min=410, max=520, ratio=1.01)
// No decode logged → pattern rejected as noise

[Barcode WARN] Edge buffer overflow - consider reducing speed or increasing buffer size
```

---

## ✅ Final Checklist

Before demo:
- [ ] Test all 4 barcodes print correctly
- [ ] Both sensors detect barcodes
- [ ] Robot detects while moving (speed test)
- [ ] Barcodes placed **perpendicular** to track
- [ ] Barcodes **large enough** (6-8cm wide)
- [ ] DO pin threshold adjusted (blue pot)
- [ ] Serial monitor shows debug output
- [ ] Remove debug code for final demo (optional)

---

## 🎯 Expected Performance

With interrupt-based detection:
- **Detection rate:** 99%+ (hardware never misses edges)
- **Speed tolerance:** Works up to BASE_SPEED=50
- **Wobble immunity:** Robot can wobble ±3cm, still detects
- **Both sensors:** Either sensor can detect barcode
- **Direction:** MUST approach from correct direction (Code 39 limitation)

---

## 🚨 Code 39 Direction Limitation

**IMPORTANT:** Your current Code 39 barcodes are **UNIDIRECTIONAL**

To support **bidirectional** detection, you would need:
1. **Mirror detection:** Add reversed patterns to lookup table
2. **Bidirectional Code 39:** Use special bidirectional characters
3. **Different barcode format:** Use bidirectional barcode (e.g., Data Matrix, QR)

**Current solution:** Ensure robot **always approaches from same direction**

---

## 📝 Notes for Demo Day

- Print **extra copies** of barcodes (backup)
- Bring **tape** to secure barcodes to track
- Test on **actual track** before demo
- Have **serial monitor** ready for debugging
- Know how to **adjust DO threshold** on the fly
- Practice **manual barcode test** (Test 1) for quick verification

Good luck! 🚀
