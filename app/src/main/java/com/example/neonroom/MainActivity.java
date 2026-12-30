package com.example.neonroom;

import android.app.Activity;
import android.app.AlertDialog;
import android.os.Handler;
import android.os.Looper;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.EditText;
import android.widget.Spinner;
import android.view.View;
import org.json.JSONObject;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.util.Log;
import android.util.TypedValue;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;

/**
 * Launcher screen.
 *
 * <p>Shows the log that the native code wrote during the previous run, plus a
 * Start VR button. The log is also served at http://127.0.0.1:8321. The screen
 * stays in the back stack: when the VR activity closes (for example because VR
 * never started), it comes back with the fresh log. No computer, no adb and no
 * universal menu are needed.
 *
 * <p>The whole screen is wrapped in try/catch on purpose: a broken log file must
 * never stop the screen from appearing.
 */
public class MainActivity extends Activity {
    private static final String TAG = "NeonRoom";
    private static final String PERMISSION_USE_SCENE = "com.oculus.permission.USE_SCENE";
    private static final int REQUEST_CODE_USE_SCENE = 1;
    private static final String LOG_FILE = "neon.log";

    private TextView logView;
    private Button startButton;
    private boolean permissionRequestPending;
    private boolean launchInProgress;
    private LogServer logServer;
    private final Handler handler=new Handler(Looper.getMainLooper());
    private final Runnable refreshTask=new Runnable(){public void run(){ refreshProject();handler.postDelayed(this,3000); }};
    private File selectedProject;
    private Spinner projectPicker;
    private ScanPlanView planView;
    private TextView projectStatus;
    private ScrollView logScroll;
    private final ArrayList<File> projects=new ArrayList<>();
    private boolean updatingProjects=false;
    private long planModified=-1,poseModified=-1;
    private JSONObject lastPlan;
    private float[] lastPose;
    private File scanRoot(){File dir=new File(getFilesDir(),"scans");dir.mkdirs();return dir;}
    private String readText(File file){
        try{return new String(Files.readAllBytes(file.toPath()),StandardCharsets.UTF_8).trim();}
        catch(Exception ignored){return "";}
    }
    private boolean writeText(File file,String value){
        try {
            File temp=new File(file.getParentFile(),file.getName()+".tmp");
            Files.write(temp.toPath(),value.getBytes(StandardCharsets.UTF_8));
            return temp.renameTo(file);
        }catch(Exception ex){Log.w(TAG,"Write error "+ex);return false;}
    }
    private File createProject(String label){
        String id="room-"+java.util.UUID.randomUUID();
        File project=new File(scanRoot(),id);
        if(!project.mkdir()||!writeText(new File(project,"name.txt"),label))return null;
        return project;
    }
    private void selectProject(File project) {
        selectedProject=project;planModified=poseModified=-1;lastPlan=null;lastPose=null;
        refreshProject();updateStartButton();
    }
    private void populateProjects(File prefer){
        updatingProjects=true;projects.clear();
        File[] list=scanRoot().listFiles(File::isDirectory);
        if(list!=null){Arrays.sort(list,Comparator.comparingLong(File::lastModified).reversed());projects.addAll(Arrays.asList(list));}
        if(projects.isEmpty()){
            File created=createProject("Room 1");if(created!=null)projects.add(created);
        }
        ArrayList<String> names=new ArrayList<>();int selection=0;
        for(int i=0;i<projects.size();i++){
            File p=projects.get(i);String name=readText(new File(p,"name.txt"));
            names.add(name.isEmpty()?p.getName():name);if(p.equals(prefer))selection=i;
        }
        ArrayAdapter<String> adapter=new ArrayAdapter<>(this,android.R.layout.simple_spinner_item,names);
        adapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        projectPicker.setAdapter(adapter);
        if(!projects.isEmpty()){projectPicker.setSelection(selection);selectProject(projects.get(selection));}
        else selectProject(null);
        updatingProjects=false;
    }
    private void newProject(){
        EditText input=new EditText(this);input.setSingleLine(true);input.setText("Room "+(projects.size()+1));
        new AlertDialog.Builder(this).setTitle("New independent scan").setMessage("Your previous project is kept. New projects have their own spatial anchor; they are not automatically merged.")
            .setView(input).setNegativeButton("Cancel",null).setPositiveButton("Create",(d,which)->{
                String label=input.getText().toString().trim();
                if(label.isEmpty())label="Room "+(projects.size()+1);
                File project=createProject(label);
                if(project!=null)populateProjects(project);else projectStatus.setText("Could not create project.");
            }).show();
    }
    private void refreshProject(){
        if(projectStatus==null||selectedProject==null)return;
        File plan=new File(selectedProject,"plan.json"),pose=new File(selectedProject,"pose.txt");
        try {
            if(plan.lastModified()!=planModified){
                planModified=plan.lastModified();lastPlan=plan.exists()?new JSONObject(readText(plan)):null;
            }
            if(pose.lastModified()!=poseModified){
                poseModified=pose.lastModified();lastPose=null;
                String[] xyz=readText(pose).split("\\s+");
                if(xyz.length==3)lastPose=new float[]{Float.parseFloat(xyz[0]),Float.parseFloat(xyz[1]),Float.parseFloat(xyz[2])};
            }
        }catch(Exception ignored){}
        if(planView!=null)planView.update(lastPlan,lastPose);
        String status=readText(new File(selectedProject,"localization.txt"));
        if(status.isEmpty())status="Ready to scan. No saved checkpoint yet.";
        if(lastPlan!=null){
            status+="\n"+lastPlan.optInt("points")+" raw points  •  "+lastPlan.optInt("triangles")+" triangles   |   "+lastPlan.optInt("confirmed")+" confirmed vertices"
                +"\n"+lastPlan.optInt("rejected")+" rejected faces  •  "+lastPlan.optInt("reductions")+" mesh reductions";
            if(lastPlan.optBoolean("capacity"))status+="\nMesh capacity reached. Use a new independent project for more space.";
        }
        if(lastPose!=null)status+=String.format(java.util.Locale.US,"\nLast tracked position: X %.2f, Y %.2f, Z %.2f m",lastPose[0],lastPose[1],lastPose[2]);
        projectStatus.setText(status);
        if(startButton!=null)startButton.setText(new File(selectedProject,"scan.bin").exists()?"Resume selected scan":"Start selected scan");
    }

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Log.i(TAG, "MainActivity.onCreate");

        try {
            buildUi();
        } catch (RuntimeException exception) {
            Log.e(TAG, "Could not build the screen: " + exception);
            showFallbackScreen(exception);
        }

        try {
            logServer = new LogServer(logFile());
            logServer.start();
        } catch (RuntimeException exception) {
            Log.w(TAG, "Could not start the log server: " + exception);
        }

        requestScenePermissionIfNeeded();
    }

    @Override
    protected void onResume() {
        super.onResume();
        launchInProgress = false;
        updateStartButton();
        refreshLog();
        refreshProject();
        handler.removeCallbacks(refreshTask);handler.postDelayed(refreshTask,3000);
    }
    @Override protected void onPause(){handler.removeCallbacks(refreshTask);super.onPause();}

    @Override
    protected void onDestroy() {
        handler.removeCallbacks(refreshTask);
        if (logServer != null) {
            logServer.stop();
        }
        super.onDestroy();
    }

    /** Version text from the build, so the headset shows which build is installed. */
    private String versionName() {
        try {
            return getPackageManager().getPackageInfo(getPackageName(), 0).versionName;
        } catch (Exception exception) {
            return "";
        }
    }

    /** Log file that the native code also writes to. Never null. */
    private File logFile() {
        return new File(getFilesDir(), LOG_FILE);
    }

    private void buildUi() {
        final TextView title=new TextView(this);
        title.setTextSize(22);title.setTextColor(Color.WHITE);title.setText("Neon Room  "+versionName());
        projectPicker=new Spinner(this);
        projectPicker.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener(){
            public void onItemSelected(AdapterView<?> a,View v,int i,long id){
                if(!updatingProjects&&i>=0&&i<projects.size())selectProject(projects.get(i));
            }
            public void onNothingSelected(AdapterView<?> a){}
        });
        startButton=new Button(this);startButton.setText("Start scan");startButton.setOnClickListener(v->startNativeActivity());
        Button newButton=new Button(this);newButton.setText("New scan");newButton.setOnClickListener(v->newProject());
        Button refreshButton=new Button(this);refreshButton.setText("Refresh");refreshButton.setOnClickListener(v->{refreshProject();refreshLog();});
        Button logButton=new Button(this);logButton.setText("Log");logButton.setOnClickListener(v->{
            refreshLog();boolean show=logScroll.getVisibility()!=View.VISIBLE;
            logScroll.setVisibility(show?View.VISIBLE:View.GONE);planView.setVisibility(show?View.GONE:View.VISIBLE);
            logButton.setText(show?"Plan":"Log");
        });
        LinearLayout actions=new LinearLayout(this);actions.setOrientation(LinearLayout.HORIZONTAL);
        actions.addView(startButton,new LinearLayout.LayoutParams(0,-2,2));
        actions.addView(newButton,new LinearLayout.LayoutParams(0,-2,1));
        actions.addView(refreshButton,new LinearLayout.LayoutParams(0,-2,1));
        actions.addView(logButton,new LinearLayout.LayoutParams(0,-2,1));
        projectStatus=new TextView(this);projectStatus.setTextColor(Color.LTGRAY);projectStatus.setTextSize(13);
        planView=new ScanPlanView(this);
        logView=new TextView(this);logView.setTextColor(Color.WHITE);logView.setTextSize(12);logView.setTypeface(Typeface.MONOSPACE);
        logScroll=new ScrollView(this);logScroll.addView(logView);logScroll.setVisibility(View.GONE);
        TextView legend=new TextView(this);legend.setTextSize(12);legend.setTextColor(Color.LTGRAY);
        legend.setText("Plan: teal = measured wall candidate, dashed amber = possible door, dashed blue = possible window. Opening labels are estimates.\n"
            +"VR: Right trigger start/pause; X display; yellow unconfirmed, green confirmed, red depth conflict. Hold left trigger 2s to clear; hold BOTH triggers 2s to save and return here.");
        LinearLayout root=new LinearLayout(this);root.setOrientation(LinearLayout.VERTICAL);root.setPadding(24,16,24,16);
        root.setBackgroundColor(Color.rgb(22,29,37));root.addView(title);root.addView(projectPicker);root.addView(actions);root.addView(projectStatus);
        root.addView(planView,new LinearLayout.LayoutParams(-1,0,1));
        root.addView(logScroll,new LinearLayout.LayoutParams(-1,0,1));root.addView(legend);
        setContentView(root);
        String active=readText(new File(getFilesDir(),"active_scan.txt"));
        File prefer=active.startsWith("room-")&&!active.contains("/")?new File(scanRoot(),active):null;
        populateProjects(prefer);
        refreshLog();
    }

    private void showFallbackScreen(RuntimeException exception) {
        final TextView text = new TextView(this);
        text.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        text.setTextColor(Color.WHITE);
        text.setText("Neon Room\n\nScreen error: " + exception);
        setContentView(text);
    }

    private void refreshLog() {
        if (logView == null) {
            return;
        }
        try {
            logView.setText(readLog());
        } catch (RuntimeException exception) {
            Log.w(TAG, "Could not refresh the log: " + exception);
        }
    }

    private String readLog() {
        final File file = logFile();
        if (!file.exists()) {
            return "No log from a previous run yet.\n\n"
                    + "Press Start Room Viewer after the spatial data permission dialog. "
                    + "If startup fails, this screen shows the last completed step.";
        }

        final StringBuilder text = new StringBuilder();
        try (BufferedReader reader =
                new BufferedReader(new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) {
                text.append(line).append('\n');
            }
        } catch (IOException exception) {
            return "Could not read the log: " + exception;
        }

        if (text.length() == 0) {
            return "The log of the last run is empty.";
        }
        return text.toString();
    }

    private void requestScenePermissionIfNeeded() {
        try {
            if (checkSelfPermission(PERMISSION_USE_SCENE) == PackageManager.PERMISSION_GRANTED) {
                Log.i(TAG, "Spatial data permission already granted");
                return;
            }
            Log.i(TAG, "Asking for " + PERMISSION_USE_SCENE);
            permissionRequestPending = true;
            updateStartButton();
            requestPermissions(new String[] {PERMISSION_USE_SCENE}, REQUEST_CODE_USE_SCENE);
        } catch (RuntimeException exception) {
            permissionRequestPending = false;
            updateStartButton();
            Log.w(TAG, "Permission check failed: " + exception);
        }
    }

    @Override
    public void onRequestPermissionsResult(
            int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != REQUEST_CODE_USE_SCENE) {
            return;
        }
        final boolean granted =
                grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
        permissionRequestPending = false;
        updateStartButton();
        Log.i(TAG, "Spatial data permission granted: " + granted);
    }

    private void updateStartButton() {
        if (startButton != null) {
            startButton.setEnabled(!permissionRequestPending && !launchInProgress && selectedProject!=null);
        }
    }

    private void startNativeActivity() {
        if (permissionRequestPending || launchInProgress) {
            return;
        }
        if(selectedProject==null||!writeText(new File(getFilesDir(),"active_scan.txt"),selectedProject.getName())){
            if(projectStatus!=null)projectStatus.setText("Cannot select project storage.");
            return;
        }
        launchInProgress = true;
        updateStartButton();

        // Leave a Java-side marker even if android_main never runs. The native
        // logger replaces it when the XR activity successfully enters C++.
        final boolean sceneGranted =
                checkSelfPermission(PERMISSION_USE_SCENE) == PackageManager.PERMISSION_GRANTED;
        final String marker = "Neon Room " + versionName()
                + ": launching native VR activity\nSpatial permission granted: "
                + sceneGranted + "\n";
        try (FileOutputStream output = new FileOutputStream(logFile(), false)) {
            output.write(marker.getBytes(StandardCharsets.UTF_8));
        } catch (IOException exception) {
            Log.w(TAG, "Could not write startup marker: " + exception);
        }
        Log.i(TAG, marker);
        refreshLog();

        // Keep the launcher in the back stack so a controlled VR failure
        // returns to the latest log. Permission denial still permits fallback VR.
        try {
            startActivity(new Intent(this, MainNativeActivity.class));
        } catch (RuntimeException exception) {
            launchInProgress = false;
            updateStartButton();
            Log.e(TAG, "Could not launch native activity: " + exception);
            try (FileOutputStream output = new FileOutputStream(logFile(), true)) {
                output.write(("Launch failed: " + exception + "\n")
                        .getBytes(StandardCharsets.UTF_8));
            } catch (IOException ignored) {
                // Logcat still has the exception.
            }
            refreshLog();
        }
    }
}
