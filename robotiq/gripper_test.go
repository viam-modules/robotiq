package robotiq

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"math"
	"net"
	"os"
	"strconv"
	"strings"
	"sync"
	"testing"
	"time"

	"go.uber.org/zap/zapcore"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/resource"
	"go.viam.com/test"
)

// Native Robotiq scale is reversed: lower is more open.
const (
	fakeOpenStop   = 3
	fakeClosedStop = 227
)

// fakeRobotiq speaks the URCap socket text protocol the module uses and simulates jaw travel.
type fakeRobotiq struct {
	mu     sync.Mutex
	pos    int
	target int
	gto    bool
	step   int
	silent bool
	sets   []string
}

func newFakeRobotiq(t *testing.T, pos, step int) (*fakeRobotiq, net.Conn) {
	t.Helper()
	f := &fakeRobotiq{pos: pos, target: pos, gto: true, step: step}
	client, server := net.Pipe()
	done := make(chan struct{})
	var wg sync.WaitGroup
	wg.Add(2)
	go func() {
		defer wg.Done()
		f.serve(server)
	}()
	go func() {
		defer wg.Done()
		ticker := time.NewTicker(5 * time.Millisecond)
		defer ticker.Stop()
		for {
			select {
			case <-done:
				return
			case <-ticker.C:
				f.tick()
			}
		}
	}()
	t.Cleanup(func() {
		close(done)
		client.Close()
		server.Close()
		wg.Wait()
	})
	return f, client
}

func (f *fakeRobotiq) goal() int {
	return max(fakeOpenStop, min(fakeClosedStop, f.target))
}

func (f *fakeRobotiq) tick() {
	f.mu.Lock()
	defer f.mu.Unlock()
	if !f.gto {
		return
	}
	if goal := f.goal(); f.pos < goal {
		f.pos = min(goal, f.pos+f.step)
	} else {
		f.pos = max(goal, f.pos-f.step)
	}
}

func (f *fakeRobotiq) serve(conn net.Conn) {
	r := bufio.NewReader(conn)
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		res := f.handle(strings.Fields(line))
		f.mu.Lock()
		silent := f.silent
		f.mu.Unlock()
		if silent {
			continue
		}
		if _, err := conn.Write([]byte(res + "\n")); err != nil {
			return
		}
	}
}

func (f *fakeRobotiq) handle(fields []string) string {
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(fields) == 2 && fields[0] == "GET" {
		switch fields[1] {
		case "POS":
			return fmt.Sprintf("POS %d", f.pos)
		case "GTO":
			if f.gto {
				return "GTO 1"
			}
			return "GTO 0"
		case "OBJ":
			if !f.gto || f.pos != f.goal() {
				return "OBJ 0"
			}
			return "OBJ 3"
		}
		return "?"
	}
	if len(fields) < 3 || fields[0] != "SET" || len(fields)%2 != 1 {
		return "?"
	}
	for i := 1; i < len(fields); i += 2 {
		v, err := strconv.Atoi(fields[i+1])
		if err != nil {
			return "?"
		}
		f.sets = append(f.sets, fields[i]+" "+fields[i+1])
		switch fields[i] {
		case "POS":
			f.target = v
		case "GTO":
			f.gto = v == 1
		}
	}
	return "ack"
}

type fakeState struct {
	pos, target int
	gto         bool
	sets        []string
}

func (f *fakeRobotiq) state() fakeState {
	f.mu.Lock()
	defer f.mu.Unlock()
	return fakeState{pos: f.pos, target: f.target, gto: f.gto, sets: append([]string(nil), f.sets...)}
}

func (f *fakeRobotiq) set(fn func(f *fakeRobotiq)) {
	f.mu.Lock()
	defer f.mu.Unlock()
	fn(f)
}

func newTestGripper(conn net.Conn, logger logging.Logger) *robotiqGripper {
	return &robotiqGripper{
		Named:           resource.NewName(gripper.API, "test").AsNamed(),
		conn:            conn,
		exchangeTimeout: exchangeTimeout,
		openLimit:       strconv.Itoa(fakeOpenStop),
		closeLimit:      strconv.Itoa(fakeClosedStop),
		calibrated:      true,
		logger:          logger,
		opMgr:           operation.NewSingleOperationManager(),
	}
}

// startSlowMove starts SetPercentOpen(0) from fully open at one unit per tick and waits for the jaw to move.
func startSlowMove(ctx context.Context, t *testing.T, timeout time.Duration) (*fakeRobotiq, *robotiqGripper, chan error) {
	t.Helper()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	g.exchangeTimeout = timeout
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	deadline := time.Now().Add(2 * time.Second)
	for f.state().pos == fakeOpenStop {
		if time.Now().After(deadline) {
			t.Fatal("jaw never started moving")
		}
		time.Sleep(5 * time.Millisecond)
	}
	return f, g, errCh
}

func requireErr(t *testing.T, errCh chan error, want error, within time.Duration) {
	t.Helper()
	select {
	case err := <-errCh:
		test.That(t, err, test.ShouldBeError, want)
	case <-time.After(within):
		t.Fatal("move did not return")
	}
}

func isMoving(t *testing.T, g *robotiqGripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	test.That(t, err, test.ShouldBeNil)
	return moving
}

func TestPercentOpenMapping(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	g.calibrated = false
	g.openLimit, g.closeLimit = "0", "255"
	test.That(t, g.Calibrate(ctx), test.ShouldBeNil)

	for _, tc := range []struct {
		percent float64
		native  int
	}{{0, fakeClosedStop}, {0.5, 115}, {1, fakeOpenStop}} {
		test.That(t, g.SetPercentOpen(ctx, tc.percent, nil), test.ShouldBeNil)
		test.That(t, f.state().pos, test.ShouldEqual, tc.native)
		got, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldAlmostEqual, tc.percent, 1.0/(fakeClosedStop-fakeOpenStop))
	}

	// Positions past the calibrated limits clamp to [0, 1].
	for native, want := range map[int]float64{0: 1, 255: 0} {
		f.set(func(f *fakeRobotiq) { f.gto = false; f.pos = native })
		got, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldEqual, want)
	}
}

func TestSetPercentOpenRange(t *testing.T) {
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1)} {
		err := g.SetPercentOpen(context.Background(), p, nil)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "between 0.0 and 1.0")
	}
	test.That(t, f.state().sets, test.ShouldBeEmpty)
}

func TestProperties(t *testing.T) {
	_, conn := newFakeRobotiq(t, 100, 50)
	props, err := newTestGripper(conn, logging.NewTestLogger(t)).Properties(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)
}

func TestNewMoveSupersedesInFlightMove(t *testing.T) {
	ctx := context.Background()
	f, g, firstCh := startSlowMove(ctx, t, exchangeTimeout)
	f.set(func(f *fakeRobotiq) { f.step = 50 })
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	requireErr(t, firstCh, context.Canceled, time.Second)

	st := f.state()
	test.That(t, st.pos, test.ShouldEqual, fakeOpenStop)
	test.That(t, st.sets, test.ShouldResemble, []string{
		"POS " + strconv.Itoa(fakeClosedStop), "GTO 1",
		"POS " + strconv.Itoa(fakeOpenStop), "GTO 1",
	})
}

func TestContextCancelEndsMove(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	_, _, errCh := startSlowMove(ctx, t, exchangeTimeout)
	cancel()
	requireErr(t, errCh, context.Canceled, 300*time.Millisecond)
}

func TestStopEndsMove(t *testing.T) {
	ctx := context.Background()
	f, g, errCh := startSlowMove(ctx, t, exchangeTimeout)
	test.That(t, g.Stop(ctx, nil), test.ShouldBeNil)
	requireErr(t, errCh, context.Canceled, 300*time.Millisecond)

	stopped := f.state()
	test.That(t, stopped.gto, test.ShouldBeFalse)
	time.Sleep(50 * time.Millisecond)
	test.That(t, f.state().pos, test.ShouldEqual, stopped.pos)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)

	// The next move re-arms motion.
	f.set(func(f *fakeRobotiq) { f.step = 50 })
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	test.That(t, f.state().pos, test.ShouldEqual, fakeOpenStop)
}

func TestIsMoving(t *testing.T) {
	ctx := context.Background()
	f, g, errCh := startSlowMove(ctx, t, exchangeTimeout)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	f.set(func(f *fakeRobotiq) { f.step = 50 })
	test.That(t, <-errCh, test.ShouldBeNil)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestDeprecatedDoCommands(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	logger, logs := logging.NewObservedTestLogger(t)
	g := newTestGripper(conn, logger)
	notice := func(key string) string {
		return fmt.Sprintf("DoCommand %q is deprecated and will be removed in a future release; "+
			"use the gripper API's SetPercentOpen and GetPercentOpen instead", key)
	}

	for range 2 {
		resp, err := g.DoCommand(ctx, map[string]interface{}{"get": true})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"pos": 100, "deprecated": notice("get")})

		resp, err = g.DoCommand(ctx, map[string]interface{}{"set": 99.6})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"position": 100, "deprecated": notice("set")})

		resp, err = g.DoCommand(ctx, map[string]interface{}{"set": 100.0, "wait": false})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"position": 100, "deprecated": notice("set")})
	}
	// "set" goes through the same move path as SetPercentOpen, re-arming motion with each target.
	test.That(t, f.state().sets[:4], test.ShouldResemble, []string{"POS 100", "GTO 1", "POS 100", "GTO 1"})

	warnings := logs.FilterMessageSnippet("will be removed in a future release").FilterLevelExact(zapcore.WarnLevel)
	test.That(t, warnings.Len(), test.ShouldEqual, 1)

	_, otherConn := newFakeRobotiq(t, 100, 50)
	_, err := newTestGripper(otherConn, logger).DoCommand(ctx, map[string]interface{}{"get": true})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, warnings.Len(), test.ShouldEqual, 1)
	test.That(t, logs.FilterMessageSnippet("will be removed in a future release").Len(), test.ShouldEqual, 2)

	resp, err := g.DoCommand(ctx, map[string]interface{}{"other": true})
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, resp, test.ShouldBeNil)
}

func requireTimeout(t *testing.T, err error) {
	t.Helper()
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, errors.Is(err, os.ErrDeadlineExceeded), test.ShouldBeTrue)
	test.That(t, errors.Is(err, context.Canceled), test.ShouldBeFalse)
	test.That(t, err.Error(), test.ShouldContainSubstring, "did not respond within")
}

func TestSilentGripperTimesOut(t *testing.T) {
	const timeout = 100 * time.Millisecond
	ctx := context.Background()
	f, g, errCh := startSlowMove(ctx, t, timeout)
	f.set(func(f *fakeRobotiq) { f.silent = true })

	select {
	case err := <-errCh:
		requireTimeout(t, err)
	case <-time.After(4 * timeout):
		t.Fatal("move did not time out")
	}

	start := time.Now()
	moving, err := g.IsMoving(ctx)
	requireTimeout(t, err)
	test.That(t, moving, test.ShouldBeFalse)
	test.That(t, g.opMgr.OpRunning(), test.ShouldBeFalse)

	requireTimeout(t, g.Stop(ctx, nil))
	test.That(t, time.Since(start), test.ShouldBeLessThan, 4*timeout)
}

func TestStopDuringSilentMoveReturns(t *testing.T) {
	const timeout = 100 * time.Millisecond
	ctx := context.Background()
	f, g, errCh := startSlowMove(ctx, t, timeout)
	f.set(func(f *fakeRobotiq) { f.silent = true })

	start := time.Now()
	requireTimeout(t, g.Stop(ctx, nil))
	test.That(t, time.Since(start), test.ShouldBeLessThan, 4*timeout)
	test.That(t, <-errCh, test.ShouldNotBeNil)
	test.That(t, g.opMgr.OpRunning(), test.ShouldBeFalse)
}
