package pl.siarko.sketch.uiLib.element.text;

public class Selection {

    private String text;

    private int selectionStart = 0;

    private int selectionEnd = 0;

    public void setText(String text){
        this.text = text;
        this.none();
    }

    public void start(int index){
        this.selectionStart = index;
    }

    public void end(int index){
        this.selectionEnd = index;
    }

    public void none(){
        this.selectionStart = 0;
        this.selectionEnd = 0;
    }

    public String getSelectedText(){
        return this.text.substring(this.selectionStart, this.selectionEnd);
    }

    public String replaceSelected(String text){
        int len = this.text.length();
        return ((this.selectionStart > 0) ? this.text.substring(0, this.selectionStart):"")+
                text+
                ((this.selectionEnd > this.selectionStart && this.selectionEnd < len)?this.text.substring(this.selectionEnd):"");
    }

}
