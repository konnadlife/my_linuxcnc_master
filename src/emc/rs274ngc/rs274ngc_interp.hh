//    Copyright 2009-2011, various authors
//
//    This program is free software; you can redistribute it and/or modify
//    it under the terms of the GNU General Public License as published by
//    the Free Software Foundation; either version 2 of the License, or
//    (at your option) any later version.
//
//    This program is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//    GNU General Public License for more details.
//
//    You should have received a copy of the GNU General Public License
//    along with this program; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.

#ifndef RS274NGC_INTERP_H
#define RS274NGC_INTERP_H
#include "rs274ngc.hh"
#include "interp_internal.hh"
#include "interp_return.hh"

class Interp : public InterpBase {

public:
 Interp();
 ~Interp() override;

/* Interface functions to call to tell the interpreter what to do.
   Return values indicate status of execution.
   These functions may change the state of the interpreter. */

// close the currently open NC code file
 int close() override;

// execute a line of NC code
 int execute(const char *command) override;
 int execute() override;

 int execute(const char *command, int line_no) override; //used for MDI calls to specify the pseudo MDI line number

// stop running
 int exit() override;

// get ready to run
 int init() override;
 void set_loop_on_main_m99(bool state) override;

// load a tool table
 int load_tool_table();

// open a file of NC code
 int open(const char *filename) override;

// read the mdi or the next line of the open NC code file
 int read(const char *mdi) override;
 int read() override;

// reset yourself
 int reset() override;

// restore interpreter variables from a file
 int restore_parameters(const char *filename);

// save interpreter variables to file
 int save_parameters(const char *filename,
                                    const double parameters[]);

// synchronize your internal model with the external world
 int synch() override;

/* Interface functions to call to get information from the interpreter.
   If a function has a return value, the return value contains the information.
   If a function returns nothing, information is copied into one of the
   arguments to the function. These functions do not change the state of
   the interpreter. */

// copy active G-codes into array [0]..[15]
 void active_g_codes(int *codes) override;

// copy active M-codes into array [0]..[9]
 void active_m_codes(int *codes) override;

// copy active F, S settings into array [0]..[2]
 void active_settings(double *settings) override;

    // Update the state vectors from a state tag
    int active_modes(int *g_codes,
		     int *mcodes,
		     double *settings,
		     StateTag const &tag) override;

    // Print contents of state tag for debugging
    void print_state_tag(StateTag const &tag) override;

// copy the text of the error message whose number is error_code into the
// error_text array, but stop at max_size if the text is longer.
 char *error_text(int error_code, char *error_text,
                                size_t max_size) override;

 void setError(const char *fmt, ...) __attribute__((format(printf,2,3)));

// copy the name of the currently open file into the file_name array,
// but stop at max_size if the name is longer
 char *file_name(char *file_name, size_t max_size) override;

// return the length of the most recently read line
 size_t line_length() override;

// copy the text of the most recently read line into the line_text array,
// but stop at max_size if the text is longer
 char *line_text(char *line_text, size_t max_size) override;

// return the current sequence number (how many lines read)
 int sequence_number() override;

// copy the function name from the stack_index'th position of the
// function call stack at the time of the most recent error into
// the function name string, but stop at max_size if the name is longer
 char *stack_name(int stack_index, char *function_name,
                                size_t max_size) override;

// Get the parameter file name from the INI file.
 int ini_load(const char *filename) override;

 int line() override { return sequence_number(); }
 int call_level() override;

 char *command(char *buf, size_t len) override { line_text(buf, len); return buf; }

 char *file(char *buf, size_t len) override { file_name(buf, len); return buf; }

 int init_tool_parameters();
 int default_tool_parameters();
 int set_tool_parameters();

 int on_abort(int reason, const char *message) override;

    void set_loglevel(int level) override;

    // for now, public - for boost.python access
 int find_named_param(const char *nameBuf, int *status, double *value);
 int store_named_param(setup_pointer settings,const char *nameBuf, double value, int override_readonly = 0);
 int add_named_param(const char *nameBuf, int attr = 0);
 int fetch_ini_param( const char *nameBuf, int *status, double *value);
 int fetch_hal_param( const char *nameBuf, int *status, double *value);
 double inicheck();

    // common combination of add_named_param and store_named_param
    // int assign_named_param(const char *nameBuf, int attr = 0, double value = 0.0);
    remap_pointer remapping(const char *code);
    remap_pointer remapping(const char letter, int number = -1);
 int find_tool_pocket(setup_pointer settings, int toolno, int *pocket);
 int find_tool_index(setup_pointer settings, int toolno, int *index);

/* Function prototypes for all  functions */

 int arc_data_comp_ijk(int move,
         CANON_PLANE plane,
         CUTTER_COMP side,
         double tool_radius,
         double current_x,
         double current_y,
         double end_x,
         double end_y,
         int ij_absolute,
         double i_number,
         double j_number,
         int p_number,
         double *center_x,
         double *center_y,
         int *turn,
         double radius_tolerance,
         double spiral_abs_tolerance,
         double spiral_rel_tolerance);

 int arc_data_comp_r(int move,
         CANON_PLANE plane,
         CUTTER_COMP side,
         double tool_radius,
         double current_x,
         double current_y,
         double end_x,
         double end_y,
         double big_radius,
         int p_number,
         double *center_x,
         double *center_y,
         int *turn,
         double radius_tolerance);

 int arc_data_ijk(int move,
         CANON_PLANE plane,
         double current_x,
         double current_y,
         double end_x,
         double end_y,
         int ij_absolute,
         double i_number,
         double j_number,
         int p_number,
         double *center_x,
         double *center_y,
         int *turn,
         double radius_tolerance,
         double spiral_abs_tolerance,
         double spiral_rel_tolerance);

 int arc_data_r(int move,
         CANON_PLANE plane,
         double current_x,
         double current_y,
         double end_x,
         double end_y,
         double radius,
         int p_number,
         double *center_x,
         double *center_y,
         int *turn,
         double radius_tolerance);
 int check_g_codes(block_pointer block, setup_pointer settings);
 int check_items(block_pointer block, setup_pointer settings);
 int check_m_codes(block_pointer block);
 int check_other_codes(block_pointer block);
 int close_and_downcase(char *line);
 void nurbs_reset_global_variables(void);
 int convert_nurbs(int move, block_pointer block, setup_pointer settings);
 int convert_spline(int move, block_pointer block, setup_pointer settings);
 int convert_g7x(int move, block_pointer block, setup_pointer settings);
 int comp_get_current(setup_pointer settings, double *x, double *y, double *z);
 int comp_set_current(setup_pointer settings, double x, double y, double z);
 int comp_get_programmed(setup_pointer settings, double *x, double *y, double *z);
 int comp_set_programmed(setup_pointer settings, double x, double y, double z);
 int convert_arc(int move, block_pointer block, setup_pointer settings);
 int convert_arc2(int move, block_pointer block,
                  setup_pointer settings,
                  double *current1, double *current2, double *current3,
                  double end1, double end2, double end3,
                  double AA_end, double BB_end, double CC_end,
                  double u_end, double v_end, double w_end,
                  double offset1, double offset2);

 int convert_arc_comp1(int move, block_pointer block,
                       setup_pointer settings,
                       double end_x, double end_y, double end_z,
                       double offset_x, double offset_y,
                       double AA_end, double BB_end, double CC_end,
                       double u_end, double v_end, double w_end);

 int convert_arc_comp2(int move, block_pointer block,
                       setup_pointer settings,
                       double end_x, double end_y, double end_z,
                       double offset_x, double offset_y,
                       double AA_end, double BB_end, double CC_end,
                       double u_end, double v_end, double w_end);
 char arc_axis1(CANON_PLANE plane);
 char arc_axis2(CANON_PLANE plane);
 int convert_axis_offsets(int g_code, block_pointer block,
                                setup_pointer settings);
 int convert_param_comment(char *comment, char *expanded, int len);
    int convert_comment(char *comment, bool enqueue = true);
 int convert_control_mode(int g_code, double tolerance, double naivecam_tolerance, setup_pointer settings);
 int convert_adaptive_mode(int g_code, setup_pointer settings);

 int convert_coordinate_system(int g_code, setup_pointer settings);
 int convert_cutter_compensation(int g_code, block_pointer block,
                                       setup_pointer settings);
 int convert_cutter_compensation_off(setup_pointer settings);
 int convert_cutter_compensation_on(CUTTER_COMP side, block_pointer block,
                                          setup_pointer settings);
 int convert_cycle(int motion, block_pointer block,
                         setup_pointer settings);
 int convert_cycle_g81(block_pointer block, CANON_PLANE plane, double x, double y,
                             double clear_z, double bottom_z);
 int convert_cycle_g82(block_pointer block, CANON_PLANE plane, double x, double y,
                             double clear_z, double bottom_z, double dwell);
 int convert_cycle_g73(block_pointer block, CANON_PLANE plane, double x, double y,
                             double r, double clear_z, double bottom_z,
                             double delta);
 int convert_cycle_g83(block_pointer block, CANON_PLANE plane, double x, double y,
                             double r, double clear_z, double bottom_z,
                             double delta);
 int convert_cycle_g74_g84(block_pointer block, CANON_PLANE plane, double x, double y,
                             double clear_z, double bottom_z,
                             CANON_DIRECTION direction, CANON_SPEED_FEED_MODE mode,
                             int motion, double dwell, int spindle);
 int convert_cycle_g85(block_pointer block, CANON_PLANE plane, double x, double y,
                             double r, double clear_z, double bottom_z);
 int convert_cycle_g86(block_pointer block, CANON_PLANE plane, double x, double y,
                             double clear_z, double bottom_z, double dwell,
                             CANON_DIRECTION direction, int spindle);
 int convert_cycle_g87(block_pointer block, CANON_PLANE plane, double x, double offset_x,
                             double y, double offset_y, double r,
                             double clear_z, double middle_z, double bottom_z,
                             CANON_DIRECTION direction, int spindle);
 int convert_cycle_g88(block_pointer block, CANON_PLANE plane, double x, double y,
                             double bottom_z, double dwell,
                             CANON_DIRECTION direction, int spindle);
 int convert_cycle_g89(block_pointer block, CANON_PLANE plane, double x, double y,
                             double clear_z, double bottom_z, double dwell);
 int convert_cycle_xy(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_cycle_yz(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_cycle_zx(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_cycle_uv(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_cycle_vw(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_cycle_wu(int motion, block_pointer block,
                            setup_pointer settings);
 int convert_distance_mode(int g_code, setup_pointer settings);
 int convert_ijk_distance_mode(int g_code, setup_pointer settings);
 int convert_lathe_diameter_mode(int g_code, block_pointer block, setup_pointer settings);
 int convert_dwell(setup_pointer settings, double time);
 int convert_feed_mode(int g_code, setup_pointer settings);
 int convert_feed_rate(block_pointer block, setup_pointer settings);
    int convert_g(block_pointer block, setup_pointer settings);
 int convert_home(int move, block_pointer block,
                        setup_pointer settings);
 int convert_savehome(int move, block_pointer block,
                        setup_pointer settings);
 int convert_length_units(int g_code, setup_pointer settings);
    int convert_m(block_pointer block, setup_pointer settings);
 int convert_modal_0(int code, block_pointer block,
                           setup_pointer settings);
 int convert_g92_is_applied(int code, block_pointer block, setup_pointer settings);
 int convert_motion(int motion, block_pointer block,
                          setup_pointer settings);
 int convert_probe(block_pointer block, int g_code, setup_pointer settings);
 int convert_retract_mode(int g_code, setup_pointer settings);
 int convert_setup(block_pointer block, setup_pointer settings);
 int convert_setup_tool(block_pointer block, setup_pointer settings);
 int convert_set_plane(int g_code, setup_pointer settings);
 int convert_speed(int spindle, block_pointer block, setup_pointer settings);
 int convert_spindle_mode(int spindle, block_pointer block, setup_pointer settings);
 int convert_stop(block_pointer block, setup_pointer settings);
 int convert_straight(int move, block_pointer block,
                            setup_pointer settings);
 int convert_straight_comp1(int move, block_pointer block,
                            setup_pointer settings,
                            double px, double py, double end_z,
                            double AA_end, double BB_end, double CC_end,
                            double u_end, double v_end, double w_end);
 int convert_straight_comp2(int move, block_pointer block,
                            setup_pointer settings,
                            double px, double py, double end_z,
                            double AA_end, double BB_end, double CC_end,
                            double u_end, double v_end, double w_end);
 int convert_threading_cycle(block_pointer block, setup_pointer settings,
                             double end_x, double end_y, double end_z);
 int convert_tool_change(setup_pointer settings);
 int convert_tool_length_offset(int g_code, block_pointer block,
                                      setup_pointer settings);
 int convert_tool_select(block_pointer block, setup_pointer settings);
 int update_tag(StateTag &tag);
 int cycle_feed(block_pointer block, CANON_PLANE plane, double end1,
                double end2, double end3);
 int cycle_traverse(block_pointer block, CANON_PLANE plane, double end1, double end2,
                          double end3);
 int enhance_block(block_pointer block, setup_pointer settings);
 int _execute(const char *command = 0);
 int execute_binary(double *left, int operation, double *right);
 int execute_binary1(double *left, int operation, double *right);
 int execute_binary2(double *left, int operation, double *right);
    int execute_block(block_pointer block, setup_pointer settings);
 int execute_unary(double *double_ptr, int operation);
 double find_arc_length(double x1, double y1, double z1,
                              double center_x, double center_y, int turn,
                              double x2, double y2, double z2);
 int find_current_in_system(setup_pointer s, int system, double *x, double *y, double *z,
                            double *a, double *b, double *c,
                            double *u, double *v, double *w);
 int find_current_in_system_without_tlo(setup_pointer s, int system, double *x, double *y, double *z,
                            double *a, double *b, double *c,
                            double *u, double *v, double *w);
 int find_ends(block_pointer block, setup_pointer settings,
               double *px, double *py, double *pz,
               double *AA_p, double *BB_p, double *CC_p,
               double *u_p, double *v_p, double *w_p);
 int find_relative(double x1, double y1, double z1,
                   double AA_1, double BB_1, double CC_1,
                   double u_1, double v_1, double w_1,
                   double *x2, double *y2, double *z2,
                   double *AA_2, double *BB_2, double *CC_2,
                   double *u_2, double *v_2, double *w_2,
                   setup_pointer settings);
 double find_straight_length(double x2, double y2, double z2,
                             double AA_2, double BB_2, double CC_2,
                             double u_w, double v_2, double w_2,
                             double x1, double y1, double z1,
                             double AA_1, double BB_1, double CC_1,
                             double u_1, double v_1, double w_1);
 double find_turn(double x1, double y1, double center_x,
                        double center_y, int turn, double x2, double y2);
 int init_block(block_pointer block);
 int inverse_time_rate_arc(double x1, double y1, double z1,
                                 double cx, double cy, int turn, double x2,
                                 double y2, double z2, block_pointer block,
                                 setup_pointer settings);
 int inverse_time_rate_straight(double end_x, double end_y, double end_z,
                                double AA_end, double BB_end, double CC_end,
                                double u_end, double v_end, double w_end,
                                block_pointer block,
                                setup_pointer settings);
 int move_endpoint_and_flush(setup_pointer, double, double);
 int parse_line(char *line, block_pointer block,
                      setup_pointer settings);
 int precedence(int an_operator);
 int _read(const char *command);
 int read_a(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_atan(char *line, int *counter, double *double_ptr,
                     double *parameters);
 int read_atsign(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_b(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_c(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_carat(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_comment(char *line, int *counter, block_pointer block,
                        double *parameters);
 int read_semicolon(char *line, int *counter, block_pointer block,
                        double *parameters);
 int read_d(char *line, int *counter, block_pointer block,
                  double *parameters);
int read_dollar(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_e(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_f(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_g(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_h(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_i(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_integer_unsigned(char *line, int *counter, int *integer_ptr);
 int read_integer_value(char *line, int *counter, int *integer_ptr,
                              double *parameters);
 int read_items(block_pointer block, char *line, double *parameters);
 int read_j(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_k(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_l(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_n_number(char *line, int *counter, block_pointer block);
 int read_m(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_o(char *line, int *counter, block_pointer block,
                  double *parameters);


 int read_one_item(char *line, int *counter, block_pointer block,
                   double *parameters);
 int read_operation(char *line, int *counter, int *operation);
 int read_operation_unary(char *line, int *counter, int *operation);
 int read_p(char *line, int *counter, block_pointer block,
                  double *parameters);



 int lookup_named_param(const char *nameBuf, double index, double *value);
    int init_readonly_param(const char *nameBuf, double value, int attr);
    int free_named_parameters(context_pointer frame);
 int save_settings(setup_pointer settings);
 int restore_settings(setup_pointer settings, int from_level);
 int restore_from_tag(StateTag const &tag) override;
 int gen_settings(
     int *int_current, int *int_saved,
     double *float_current, double *float_saved,
     std::string &cmd);
 int gen_m_codes(int *current, int *saved, std::string &cmd);
    int gen_restore_cmd(int *current_g,
			int *current_m,
			double *current_settings,
			StateTag const &saved,
			std::string &cmd);
 int read_name(char *line, int *counter, char *nameBuf);
 int read_named_parameter(char *line, int *counter, double *double_ptr,
                          double *parameters, bool check_exists);
 int read_parameter(char *line, int *counter, double *double_ptr,
                          double *parameters, bool check_exists);
 int read_parameter_setting(char *line, int *counter,
                                  block_pointer block, double *parameters);
 int read_bracketed_parameter(char *line, int *counter, double *double_ptr,
                          double *parameters, bool check_exists);
 int read_named_parameter_setting(char *line, int *counter,
                                  char **param, double *parameters);
 int read_q(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_r(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_real_expression(char *line, int *counter,
                                double *hold2, double *parameters);
 int read_real_number(char *line, int *counter, double *double_ptr);
 int read_real_value(char *line, int *counter, double *double_ptr,
                           double *parameters);
 int read_s(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_t(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_text(const char *command, FILE * inport, char *raw_line,
                     char *line, int *length);
 int read_unary(char *line, int *counter, double *double_ptr,
                      double *parameters);
 int read_u(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_v(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_w(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_x(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_y(char *line, int *counter, block_pointer block,
                  double *parameters);
 int read_z(char *line, int *counter, block_pointer block,
                  double *parameters);
 int refresh_actual_position(setup_pointer settings);
 void rotate(double *x, double *y, double t);
 int set_probe_data(setup_pointer settings);
 int write_g_codes(block_pointer block, setup_pointer settings);
 int write_m_codes(block_pointer block, setup_pointer settings);
 int write_settings(setup_pointer settings);
 int write_state_tag(block_pointer block, setup_pointer settings,
		     StateTag &state);
 int write_canon_state_tag(block_pointer block, setup_pointer settings);
 int unwrap_rotary(double *, double, double, double, char);

  // O_word stuff

 int findFile( // ARGUMENTS
		     char *direct,  // the directory to start looking in
		     char *target,  // the name of the file to find
		     char *foundFileDirect); // where to store the result

 int control_save_offset(    /* ARGUMENTS                   */
			 // int line,                  /* (o-word) line number        */
  block_pointer block,       /* pointer to a block of RS274/NGC instructions */
  setup_pointer settings);   /* pointer to machine settings */

 int control_save_offset(
  block_pointer block,
  const char *o_name,        /* o_name key */
  setup_pointer settings);

 int control_find_oword(     /* ARGUMENTS                   */
  const char *o_name,        /* o-word name                 */
  setup_pointer settings,    /* pointer to machine settings */
  offset_pointer *ppo);

 int control_find_oword(     /* ARGUMENTS                   */
  block_pointer block,       /* block pointer to get (o-word) name        */
  setup_pointer settings,    /* pointer to machine settings */
  offset_pointer *ppo);
//  int *o_index);             /* the index of o-word (returned) */

 int control_back_to(        /* ARGUMENTS                   */
  block_pointer block, // pointer to block
  setup_pointer settings);   /* pointer to machine settings */

 // establish a new subroutine context
 int enter_context(setup_pointer settings, block_pointer block);
 // leave current subroutine context
 int leave_context(setup_pointer settings, bool restore = true);

    //int call_fsm(setup_pointer settings, int event);
    //int execute_pycall(setup_pointer settings, const char *name, int call_phase);
 int execute_call(setup_pointer settings, context_pointer current_frame, int call_type);
 int execute_return(setup_pointer settings,  context_pointer current_frame, int call_type);
 void loop_to_beginning(setup_pointer settings);
    //int execute_remap(setup_pointer settings, int call_phase);   // remap call state machine
    int handler_returned( setup_pointer settings,
			  context_pointer active_frame, const char *name, bool osub);
int read_inputs(setup_pointer settings);

 int convert_control_functions( /* ARGUMENTS           */
  block_pointer block,       /* pointer to a block of RS274/NGC instructions */
  setup_pointer settings);   /* pointer to machine settings */


 // parse a REMAP= descriptor from the INI file
 int parse_remap(const char *inistring, int lineno);

 // step through parsed block and collect remapped items in
 // block.remappings set
    int find_remappings(block_pointer block, setup_pointer settings);

 // establish a new remapping context
 int enter_remap(void);
 // leave current remapping context
 int leave_remap(void);

 // callback when remapping handler done
 int remap_finished( int status);

 int report_error(setup_pointer settings,int status,const char *text);

 //  add named params/param dict if argspec given
 // present optional words to the subroutine's local variables and Py dict
    int add_parameters(setup_pointer settings, block_pointer cblock,
		       char *posarglist);

 int init_named_parameters();
    int init_python_predef_parameter(const char *name);

    bool remap_in_progress(const char *code);
    int convert_remapped_code(block_pointer block,
			       setup_pointer settings,
			      int phase,
			      char letter,
			      int number = -1);

    bool is_pycallable(setup_pointer settings, const char *module, const char *funcname);

#define OWORD_MODULE "oword"
#define REMAP_MODULE "remap"
#define NAMEDPARAMS_MODULE "namedparams"
    // describes intended use, and hence parameter and return value
    // interpretation
    enum py_calltype { PY_OWORDCALL,
		       PY_FINISH_OWORDCALL,
		       PY_PROLOG,
		       PY_FINISH_PROLOG,
		       PY_BODY,
		       PY_FINISH_BODY,
		       PY_EPILOG,
		       PY_FINISH_EPILOG,
		       PY_INTERNAL,
		       PY_EXECUTE,
		       PY_PLUGIN_CALL
    };
    int pycall(setup_pointer settings,
	       context_pointer frame,
	       const char *module,
	       const char *funcname,
	       int calltype);
    int py_execute(const char *cmd, bool as_file = false); // for (py, ....) comments
    int py_reload();
    FILE *find_ngc_file(setup_pointer settings,const char *basename, char *foundhere = NULL);

    const char *getSavedError();
    // set error message text without going through printf format interpretation
    int setSavedError(const char *msg);

    int unwind_call(int status, const char *file, int line, const char *function);


 int convert_straight_indexer(int anum, int jnum, block* blk, setup* settings);
 int issue_straight_index(int anum, int jnum, double end, int lineno, setup* settings);

 void doLog(unsigned int flags, const char *file, int line,
	    const char *fmt, ...) __attribute__((format(printf,5,6)));

 const char *interp_status(int status);

    //technically this violates encapsulation rules but is needed for
    // the Python introspection module

 FILE *log_file;

 read_function_pointer _readers[256];
 static const read_function_pointer default_readers[256];

 setup _setup;

 enum {
     AXIS_MASK_X =   1, AXIS_MASK_Y =   2, AXIS_MASK_Z =   4,
     AXIS_MASK_A =   8, AXIS_MASK_B =  16, AXIS_MASK_C =  32,
     AXIS_MASK_U =  64, AXIS_MASK_V = 128, AXIS_MASK_W = 256,
 };

 InterpReturn check_g74_g84_spindle(GCodes motion, CANON_DIRECTION dir);

private:
    [[nodiscard]] static bool is_parameter_readonly(int index);

    [[nodiscard]] static bool is_any_m_code_remapped(block_pointer block, setup_pointer settings);
    [[nodiscard]] static bool is_user_defined_m_code(block_pointer block, setup_pointer settings,
                                                     int m_group);
    [[nodiscard]] static bool is_m_code_remappable(int m_code);
    [[nodiscard]] static bool is_g_code_remappable(int g_code);
    [[nodiscard]] bool is_user_defined_g_code(int g_code);

    static const int gees[];
    static const int ems[];
    static const int required_parameters[];
    static const int readonly_parameters[];
    static const int n_readonly_parameters;
/* ========================================================================
   === 新增：32轴系统支持（基于C变量方案）===
   ======================================================================== */

// --- 常量定义 ---
public:
    // 轴数量定义
    static const int MAX_AXES = 32;           // 系统支持的最大轴数
    static const int LEGACY_AXES = 9;         // 传统轴数量（XYZABCUVW）
    static const int EXTENDED_AXES = 23;      // 扩展轴数量（HH到ZZ）
    static const int RESERVED_C_VARS = 7;     // 保留的C变量数（C9-C15）
    
    // C变量索引范围
    static const int C_VAR_MIN = 0;           // C变量最小索引
    static const int C_VAR_MAX = 31;          // C变量最大索引
    static const int C_VAR_EXTENDED_START = 16; // 扩展轴C变量起始索引
    
    // 参数编号范围（LinuxCNC参数系统）
    // C变量通常映射到 #5221-#5252 (0-31)
    static const int PARAM_C_VAR_BASE = 5221; // C0对应的参数号
    
    // 传统轴名称常量（用于快速查找）
    static const char LEGACY_AXIS_NAMES[LEGACY_AXES];  // "XYZABCUVW"

// --- 轴信息结构体 ---
public:
    /**
     * @brief 轴信息描述结构
     * 
     * 每个轴都有唯一的信息描述，包含多种命名和索引方式
     * 这样可以在不同场景下快速查找和转换
     */
    struct AxisInfo {
        // 基本信息
        const char* legacy_name;    // 传统轴名（单字母）："X","Y"等，扩展轴为NULL
        const char* pmac_name;      // PMAC风格名称："X","Y","HH","LL"等（用于显示/日志）
        
        // 索引信息
        int c_var_index;            // C变量索引：0-31 (C0-C31)
        int axis_index;             // 统一轴索引：0-31
        int param_number;           // LinuxCNC参数编号：5221-5252
        
        // 标志位
        bool is_legacy;             // 是否为传统9轴
        bool is_extended;           // 是否为扩展轴
        bool is_reserved;           // 是否为保留位置（C9-C15）
        bool is_rotary;             // 是否为旋转轴（ABC等）
        
        // 显示信息
        const char* description;    // 轴描述（用于错误信息）
    };
    
    // 静态轴映射表（在.cc文件中定义）
    static const AxisInfo axis_map[MAX_AXES];

// --- 轴查询和映射函数 ---
public:
    /**
     * @brief 根据C变量索引获取轴信息
     * @param c_index C变量索引 (0-31)
     * @return 轴信息指针，如果无效返回NULL
     * 
     * 示例：get_axis_by_c_var(16) -> HH轴信息
     */
    static const AxisInfo* get_axis_by_c_var(int c_index);
    
    /**
     * @brief 根据统一轴索引获取轴信息
     * @param axis_index 轴索引 (0-31)
     * @return 轴信息指针，如果无效返回NULL
     * 
     * 示例：get_axis_by_index(0) -> X轴信息
     *       get_axis_by_index(9) -> HH轴信息
     */
    static const AxisInfo* get_axis_by_index(int axis_index);
    
    /**
     * @brief 根据传统轴名获取轴信息
     * @param axis_letter 轴名字母 ('X', 'Y', 'Z'等)
     * @return 轴信息指针，如果无效返回NULL
     * 
     * 示例：get_axis_by_legacy_name('X') -> X轴信息
     */
    static const AxisInfo* get_axis_by_legacy_name(char axis_letter);
    
    /**
     * @brief 根据PMAC名称获取轴信息
     * @param pmac_name PMAC轴名 ("X", "HH", "LL"等)
     * @return 轴信息指针，如果无效返回NULL
     * 
     * 示例：get_axis_by_pmac_name("HH") -> HH轴信息
     */
    static const AxisInfo* get_axis_by_pmac_name(const char* pmac_name);
    
    /**
     * @brief 根据参数编号获取轴信息
     * @param param_num 参数编号 (5221-5252)
     * @return 轴信息指针，如果无效返回NULL
     */
    static const AxisInfo* get_axis_by_param_number(int param_num);

// --- 轴类型判断函数 ---
public:
    /**
     * @brief 判断C变量索引是否为有效轴位置变量
     * @param c_index C变量索引
     * @return true=该C变量映射到轴位置，false=普通C变量或保留
     */
    static bool is_axis_c_var(int c_index);
    
    /**
     * @brief 判断轴索引是否为扩展轴
     * @param axis_index 轴索引
     * @return true=扩展轴(9-31)，false=传统轴(0-8)
     */
    static bool is_extended_axis(int axis_index);
    
    /**
     * @brief 判断轴索引是否为传统轴
     * @param axis_index 轴索引
     * @return true=传统轴(0-8)，false=扩展轴
     */
    static bool is_legacy_axis(int axis_index);
    
    /**
     * @brief 判断C变量索引是否为保留位置
     * @param c_index C变量索引
     * @return true=保留位置(C9-C15)
     */
    static bool is_reserved_c_var(int c_index);
    
    /**
     * @brief 判断轴是否为旋转轴
     * @param axis_index 轴索引
     * @return true=旋转轴
     */
    static bool is_rotary_axis(int axis_index);
    
    /**
     * @brief 判断参数编号是否为轴位置参数
     * @param param_num 参数编号
     * @return true=轴位置参数
     */
    static bool is_axis_param(int param_num);

// --- 轴位置管理函数 ---
public:
    /**
     * @brief 获取指定轴的当前位置（机械坐标）
     * @param axis_index 轴索引 (0-31)
     * @return 当前位置值，单位为当前单位系统（mm或inch）
     */
    double get_axis_current_position(int axis_index);
    
    /**
     * @brief 设置指定轴的当前位置（机械坐标）
     * @param axis_index 轴索引 (0-31)
     * @param value 位置值
     */
    void set_axis_current_position(int axis_index, double value);
    
    /**
     * @brief 获取指定轴的程序位置（工件坐标）
     * @param axis_index 轴索引 (0-31)
     * @return 程序位置值
     */
    double get_axis_program_position(int axis_index);
    
    /**
     * @brief 设置指定轴的程序位置（工件坐标）
     * @param axis_index 轴索引 (0-31)
     * @param value 位置值
     */
    void set_axis_program_position(int axis_index, double value);
    
    /**
     * @brief 获取指定轴的偏移量
     * @param axis_index 轴索引 (0-31)
     * @return 偏移量（包括G92、坐标系偏移等）
     */
    double get_axis_offset(int axis_index);
    
    /**
     * @brief 设置指定轴的偏移量
     * @param axis_index 轴索引 (0-31)
     * @param value 偏移值
     */
    void set_axis_offset(int axis_index, double value);
    
    /**
     * @brief 判断轴是否有效/启用
     * @param axis_index 轴索引 (0-31)
     * @return true=该轴已配置且启用
     */
    bool is_axis_enabled(int axis_index);
    
    /**
     * @brief 设置轴的启用状态
     * @param axis_index 轴索引 (0-31)
     * @param enabled true=启用，false=禁用
     */
    void set_axis_enabled(int axis_index, bool enabled);

// --- 传统轴位置访问（向后兼容）---
private:
    /**
     * @brief 从传统字段获取轴位置（内部使用）
     * @param settings setup指针
     * @param axis_letter 轴名字母
     * @return 位置值
     * 
     * 用于从 setup 的 current_x, current_y 等字段读取
     */
    double get_legacy_axis_position(setup_pointer settings, char axis_letter);
    
    /**
     * @brief 设置传统字段的轴位置（内部使用）
     * @param settings setup指针
     * @param axis_letter 轴名字母
     * @param value 位置值
     * 
     * 用于写入 setup 的 current_x, current_y 等字段
     */
    void set_legacy_axis_position(setup_pointer settings, 
                                   char axis_letter, 
                                   double value);

// --- 扩展轴运动处理函数 ---
public:
    /**
     * @brief 查找所有32轴的目标端点位置
     * 
     * 扩展原有的 find_ends() 函数，支持32轴
     * 
     * @param block 当前block指针
     * @param settings setup指针
     * @param end_positions 输出：32个轴的目标位置数组
     * @param axes_specified 输出：32个轴是否在block中被指定的标志
     * @return INTERP_OK或错误码
     */
    int find_ends_all_axes(block_pointer block, 
                           setup_pointer settings,
                           double end_positions[MAX_AXES],
                           bool axes_specified[MAX_AXES]);
    
    /**
     * @brief 直线运动（支持32轴）
     * 
     * 扩展原有的 convert_straight() 函数
     * 
     * @param move 运动模式 (G0, G1等)
     * @param block 当前block指针
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int convert_straight_all_axes(int move, 
                                   block_pointer block,
                                   setup_pointer settings);
    
    /**
     * @brief 圆弧运动（支持扩展轴的直线插补）
     * 
     * 对于扩展轴，在圆弧运动期间进行直线插补
     * 
     * @param move 运动模式 (G2, G3等)
     * @param block 当前block指针
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int convert_arc_all_axes(int move,
                             block_pointer block,
                             setup_pointer settings);
    
    /**
     * @brief 刷新所有轴的实际位置
     * 
     * 扩展原有的 refresh_actual_position() 函数
     * 从CANON层读取所有轴的实际位置并更新到setup
     * 
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int refresh_all_axes_position(setup_pointer settings);

// --- C变量与轴位置同步函数 ---
public:
    /**
     * @brief 初始化所有轴的C变量和命名参数
     * 
     * 在解释器初始化时调用，创建：
     * - C0-C31 对应的参数
     * - _kinposaxisX, _kinposaxisHH 等命名参数
     * 
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int init_axis_c_vars(setup_pointer settings);
    
    /**
     * @brief 将轴位置同步到C变量
     * 
     * 更新 C0-C31 和 _kinposaxisXX 参数为当前轴位置
     * 在每次运动后、读取参数前调用
     * 
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int sync_axis_to_c_vars(setup_pointer settings);
    
    /**
     * @brief 从C变量读取轴位置到setup
     * 
     * 用于处理直接修改C变量的情况（如 #5236=100）
     * 
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int sync_c_vars_to_axis(setup_pointer settings);
    
    /**
     * @brief 从block中的C变量赋值提取轴位置
     * 
     * 解析block中对C0-C31的赋值，提取为轴目标位置
     * 
     * @param block 当前block指针
     * @param settings setup指针
     * @param axis_values 输出：提取的轴值数组
     * @param axes_specified 输出：哪些轴被指定
     * @return INTERP_OK或错误码
     */
    int extract_axis_from_c_vars(block_pointer block,
                                  setup_pointer settings,
                                  double axis_values[MAX_AXES],
                                  bool axes_specified[MAX_AXES]);

// --- 坐标转换函数（扩展到32轴）---
public:
    /**
     * @brief 在指定坐标系中查找当前位置（32轴版本）
     * 
     * 扩展原有的 find_current_in_system() 函数
     * 
     * @param settings setup指针
     * @param system 坐标系编号
     * @param positions 输出：32轴位置数组
     * @return INTERP_OK或错误码
     */
    int find_current_in_system_all_axes(setup_pointer settings, 
                                         int system,
                                         double positions[MAX_AXES]);
    
    /**
     * @brief 计算相对位置（32轴版本）
     * 
     * @param start_positions 起始位置数组[32]
     * @param end_positions 输入/输出：终点位置数组[32]
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int find_relative_all_axes(double start_positions[MAX_AXES],
                               double end_positions[MAX_AXES],
                               setup_pointer settings);
    
    /**
     * @brief 计算直线运动长度（32轴版本）
     * 
     * @param start_positions 起始位置数组[32]
     * @param end_positions 终点位置数组[32]
     * @param axes_mask 参与计算的轴掩码
     * @return 运动长度
     */
    double find_straight_length_all_axes(double start_positions[MAX_AXES],
                                          double end_positions[MAX_AXES],
                                          unsigned long long axes_mask);

// --- 单位转换和缩放（32轴）---
public:
    /**
     * @brief 单位转换（英寸<->毫米）应用到所有轴
     * 
     * @param positions 位置数组[32]
     * @param from_unit 源单位 (CANON_UNITS_INCHES 或 CANON_UNITS_MM)
     * @param to_unit 目标单位
     */
    void convert_units_all_axes(double positions[MAX_AXES],
                                int from_unit,
                                int to_unit);
    
    /**
     * @brief 获取轴的单位转换因子
     * 
     * @param axis_index 轴索引
     * @param from_unit 源单位
     * @param to_unit 目标单位
     * @return 转换因子
     */
    double get_axis_unit_factor(int axis_index, int from_unit, int to_unit);

// --- 错误处理和调试 ---
public:
    /**
     * @brief 获取轴的描述字符串（用于错误信息）
     * 
     * @param axis_index 轴索引
     * @return 描述字符串，如 "X axis", "HH axis (C16)"
     */
    const char* get_axis_description(int axis_index);
    
    /**
     * @brief 打印所有轴的当前状态（调试用）
     * 
     * @param settings setup指针
     * @param prefix 日志前缀
     */
    void print_all_axes_status(setup_pointer settings, const char* prefix);
    
    /**
     * @brief 验证轴配置的一致性
     * 
     * 检查 setup 中的传统字段和统一数组是否一致
     * 
     * @param settings setup指针
     * @return INTERP_OK或错误码
     */
    int validate_axis_consistency(setup_pointer settings);

// --- 内部辅助函数（私有）---
private:
    /**
     * @brief C变量值到轴位置的转换
     * 
     * 考虑单位系统、缩放等因素
     * 
     * @param c_index C变量索引
     * @param c_value C变量值
     * @param settings setup指针
     * @return 转换后的轴位置
     */
    double c_var_to_axis_position(int c_index, 
                                   double c_value,
                                   setup_pointer settings);
    
    /**
     * @brief 轴位置到C变量值的转换
     * 
     * @param axis_index 轴索引
     * @param position 轴位置
     * @param settings setup指针
     * @return 转换后的C变量值
     */
    double axis_position_to_c_var(int axis_index, 
                                   double position,
                                   setup_pointer settings);
    
    /**
     * @brief 同步传统轴字段到统一数组
     * 
     * 将 setup.current_x/y/z 等同步到 setup.axis_current[0-8]
     * 保证数据一致性
     * 
     * @param settings setup指针
     */
    void sync_legacy_to_unified(setup_pointer settings);
    
    /**
     * @brief 同步统一数组到传统轴字段
     * 
     * 将 setup.axis_current[0-8] 同步到 setup.current_x/y/z 等
     * 保证向后兼容
     * 
     * @param settings setup指针
     */
    void sync_unified_to_legacy(setup_pointer settings);
};

#endif
